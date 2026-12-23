"""How hot the driver board gets inside the motor, from its real copper on all six layers.

    python pcb/driver/heat.py        (Python with numpy, scipy, opencv and matplotlib; calls KiCad's own to read the board)

Heat spreads through copper and glass fibre, crosses between layers through every via, and leaves through still air, radiation,
the four board screws and the thermal pads on the cover. The motor's own heat sets the temperature around the board (sim/results/losses.json).
Writes heat.json and heat.png. Figures marked "assumed" are not from a datasheet.
"""
import json
import os
import subprocess
import sys

import cv2
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import copper  # noqa: E402
import sizing  # noqa: E402

FINE, K = .1, 5                                  # mm; cells of .5 mm
N = int(54 / FINE)
M = N // K
CELL = FINE * K * 1e-3
CU, FR4_XY, FR4_Z = 390., .8, .3                 # W/mK
THICK = [35e-6, 17.5e-6, 17.5e-6, 17.5e-6, 17.5e-6, 35e-6]
DEPTH = np.array(copper.DEPTH) * 1e-3
AIR, SIGMA, EPS = .029, 5.67e-8, .74             # still air at 80 C; radiation between solder mask and anodised aluminium (assumed)
GAP_TOP, GAP_BOTTOM = 7.7e-3, 4.7e-3
SCREW = 1 / (1 / (2000 * 17e-6) + 1e-4 / (FR4_Z * 17e-6))      # W/K: each board screw's metal post (17 mm2, 2000 W/m2K contact, assumed)
JC, JC_TOP = dict(Q=1.9, U1=2.0), dict(Q=20., U1=13.9)          # K/W, datasheets; transistor through its top is assumed
PAD_K, PAD_T = 5.0, 1.0e-3                       # thermal pad on the cover: Bergquist GAP PAD TGP 5000, 1 mm
PAD_AREA = dict(Q=3.1e-3 * 3.1e-3, U1=7e-3 * 7e-3)
LIMIT = {"transistors": 150, "driver chip": 150, "processor": 130, "encoder": 125, "storage capacitors": 125, "CAN chip": 125}


def powers(amps, rpm, hold=False):
    """Heat of each part (W). hold: standing still with the whole peak current in wire A, the worst case for one transistor."""
    s, F = sizing, sizing.F
    p = {}
    edge = lambda i: F * (s.V * i * s.T_EDGE + s.V * s.QRR + s.V * s.QOSS)
    dead = lambda i: F * 2 * s.DEAD * s.VSD * i
    if hold:
        for k, i in enumerate((amps, amps / 2, amps / 2)):
            for j in (1, 2):                     # wire A pushes current out: its upper transistor switches, the lower one conducts in the dead time
                hard = (j == 1) == (k == 0)
                p["Q%d" % (2 * k + j)] = i * i * s.RON / 2 + (edge(i) if hard else dead(i))
            p["R%d01" % (k + 1)] = i * i * s.SHUNT / 2
        cu = .09 * (amps / 8) ** 2
    else:
        r = s.inverter(amps, rpm)
        for k in range(6):
            p["Q%d" % (k + 1)] = r["transistors_W"] / 6
        for k in (1, 2, 3):
            p["R%d01" % k] = r["shunts_W"] / 3
        cu = .09 * (amps / 8) ** 2
    p["U1"] = .0105 * s.V + 6 * s.QG * F * s.V * 1.5 + .06      # its own supply current, gate drive, and its 3.3 V converter (assumed 88%)
    p.update(L1=.02, D2=.03, U2=.13, U3=.05, U4=.06)
    p["copper"] = cu
    return p


class Board:
    def __init__(self):
        os.makedirs(os.path.join(HERE, "out"), exist_ok=True)
        subprocess.run([copper.KICAD, os.path.join(HERE, "copper.py"), "dump"], check=True, stderr=subprocess.DEVNULL)
        with open(copper.TMP) as f:
            D = json.load(f)
        q = lambda p: np.round((np.array(p) + 27) / FINE * 16 - 8).astype(np.int32)

        def fill(p, holes=()):
            m = np.zeros((N, N), np.uint8)
            cv2.fillPoly(m, [q(p)] + [q(h) for h in holes], 1, cv2.LINE_8, 4)
            return m
        nets = sorted({k for _, k, _, _ in D["shapes"]})
        own = np.full((6, N, N), -1, np.int16)
        for n, k, p, h in D["shapes"]:
            own[n][fill(p, h) > 0] = nets.index(k)
        coarse = lambda m: m.reshape(M, K, M, K).mean((1, 3))
        yy, xx = (np.mgrid[:N, :N] + .5) * FINE - 27
        solid = np.hypot(xx, yy) < 26.5
        for a in (45, 135, 225, 315):
            solid &= np.hypot(xx - 24.6 * np.cos(np.radians(a)), yy - 24.6 * np.sin(np.radians(a))) > 3.7
        self.area = coarse(solid.astype(float)) * CELL ** 2
        on = self.area > 0
        self.idx = np.full((6, M, M), -1)
        self.idx[:, on] = np.arange(6 * on.sum()).reshape(6, -1)
        self.n = 6 * int(on.sum())
        I, J, G = [], [], []

        def link(a, b, g):
            ok = (a >= 0) & (b >= 0) & (g > 0)
            I.append(a[ok]), J.append(b[ok]), G.append(g[ok])
        glass = FR4_XY * 1.6e-3 / 6
        for n in range(6):
            s = CU * THICK[n] * coarse((own[n] >= 0).astype(float)) + glass
            for a, b in ((np.s_[1:, :], np.s_[:-1, :]), (np.s_[:, 1:], np.s_[:, :-1])):
                link(self.idx[n][a].ravel(), self.idx[n][b].ravel(), (2 * s[a] * s[b] / (s[a] + s[b])).ravel())
            if n < 5:
                link(self.idx[n].ravel(), self.idx[n + 1].ravel(), (FR4_Z * self.area / (DEPTH[n + 1] - DEPTH[n])).ravel())
        for x, y, d, k in D["holes"]:                          # a via only carries heat to layers where its own net has copper
            j, i = int((y + 27) / FINE), int((x + 27) / FINE)
            r = int(round(d / 2 / FINE)) + 1
            hit = [n for n in range(6) if (own[n][j - r:j + r + 1, i - r:i + r + 1] == nets.index(k)).any()]
            for a, b in zip(hit, hit[1:]):
                g = CU * np.pi * d * 1e-3 * copper.PLATING * 1e-3 / (DEPTH[b] - DEPTH[a])
                link(self.idx[a, j // K, i // K].reshape(1), self.idx[b, j // K, i // K].reshape(1), np.array([g]))
        self.I, self.J, self.G = np.concatenate(I), np.concatenate(J), np.concatenate(G)
        self.pads = {}
        for name, shapes in D["pads"].items():
            ref, num = name.split(".", 1)
            if (ref[0] == "Q" and num != "5") or (ref in ("U1", "U2") and num != "49"):
                continue                                       # these chips give their heat to the large pad underneath
            for n, p in shapes:
                w = coarse(fill(p).astype(float))
                self.pads.setdefault(ref, np.zeros((6, M, M)))[n] += w
        for ref in ("U1", "U2"):                               # keep the chip's own side only
            keep = 5 if ref == "U1" else 0
            self.pads[ref][[n for n in range(6) if n != keep]] = 0

    def solve(self, p, around, pads=False):
        """Temperature of every cell and part, with everything around the board at `around` (C)."""
        hot = around + 25 + 273.15
        rad = 4 * SIGMA * EPS * hot ** 3
        env = np.zeros(self.n)
        for n, gap in ((0, GAP_TOP), (5, GAP_BOTTOM)):
            k = self.idx[n][self.area > 0]
            env[k] += (AIR / gap + rad) * self.area[self.area > 0]
        for a in range(0, 360, 90):
            x, y = 22.5 * np.cos(np.radians(a)), 22.5 * np.sin(np.radians(a))
            yy, xx = (np.mgrid[:M, :M] + .5) * FINE * K - 27
            r = np.hypot(xx - x, yy - y)
            k = self.idx[0][(r > 1.1) & (r < 2.6) & (self.area > 0)]
            env[k] += SCREW / len(k)
        q = np.zeros(self.n)
        on = self.idx >= 0
        weight = {}
        for ref, m in self.pads.items():
            w = np.zeros(self.n)
            w[self.idx[on]] = m[on]
            weight[ref] = w / w.sum()
        extra = []                                             # parts under a thermal pad: heat splits between the board and the cover
        for ref, w_ in p.items():
            if ref == "copper":
                q[self.idx[5][self.area > 0]] += w_ / (self.area > 0).sum()
                continue
            kind = "Q" if ref[0] == "Q" else ref
            if pads and kind in PAD_AREA:
                up = JC_TOP[kind] + PAD_T / (PAD_K * PAD_AREA[kind])
                extra.append((ref, 1 / (JC[kind] + up)))
                q += weight[ref] * w_ * up / (JC[kind] + up)
            else:
                q += weight[ref] * w_
        A = coo_matrix((np.concatenate([self.G, self.G, -self.G, -self.G]),
                        (np.concatenate([self.I, self.J, self.I, self.J]), np.concatenate([self.I, self.J, self.J, self.I]))), shape=(self.n,) * 2).tocsc()
        A = A + coo_matrix((env, (range(self.n), range(self.n))), shape=(self.n,) * 2).tocsc()
        lu = splu(A)
        t = lu.solve(q)
        if extra:                                              # each pad pulls on its part's average temperature (Woodbury)
            U = np.stack([weight[r] for r, _ in extra], 1)
            g = np.array([g for _, g in extra])
            Z = lu.solve(U)
            t = t - Z @ np.linalg.solve(np.diag(1 / g) + U.T @ Z, U.T @ t)
        rise = {r: float(weight[r] @ t) for r in weight}
        for ref, w_ in p.items():                              # junctions
            kind = "Q" if ref[0] == "Q" else ref
            if kind in JC:
                down = w_
                if pads:
                    up = JC_TOP[kind] + PAD_T / (PAD_K * PAD_AREA[kind])
                    down = (w_ * up - rise[ref]) / (JC[kind] + up)
                rise[ref] += JC[kind] * down
        rise["U2"] += p["U2"] * 10                             # processor to its pad (assumed)
        through_board = float(env @ t)
        T = np.full(self.idx.shape, np.nan)
        T[on] = around + t[self.idx[on]]
        parts = {"transistors": max(rise["Q%d" % k] for k in range(1, 7)), "driver chip": rise["U1"], "processor": rise["U2"], "encoder": rise["U3"],
                 "storage capacitors": max(rise["C1"], rise["C2"], rise["C3"]), "CAN chip": rise["U4"]}
        return T, {k: round(around + v, 1) for k, v in parts.items()}, through_board


def main():
    b = Board()
    with open(os.path.join(HERE, "..", "..", "sim", "results", "losses.json")) as f:
        base = {(q["amps_peak"], q["rpm"]): {k: v["base"] for k, v in q["temps_C"].items()} for q in json.load(f)["points"]}
    plate, alone = "On a 100 x 100 mm aluminium plate", "Standing alone"
    cases = [("5 A at 2000 rpm, standing alone", (5, 2000), base[5, 2000][alone]), ("8 A at 2000 rpm, on a metal plate", (8, 2000), base[8, 2000][plate]),
             ("8 A holding still, on a metal plate", (8, 0, True), base[8, 1000][plate])]
    out, maps = dict(limits_C=LIMIT, cases={}), []
    for name, args, around in cases:
        p = powers(*args)
        r = dict(heat_W=round(sum(p.values()), 2), base_C=round(around, 1))
        for key, pads in (("without_pads_C", False), ("with_pads_C", True)):
            T, parts, thru = b.solve(p, around, pads)
            if not pads:
                assert abs(thru / sum(p.values()) - 1) < .01, "heat in and out differ"
            r[key] = parts
            maps.append((name, pads, T[5]))
        r["over_limit"] = [k for k, v in r["with_pads_C"].items() if v > LIMIT[k]]
        out["cases"][name] = r
        print(name, "| base %.0f C, heat %.1f W" % (around, r["heat_W"]))
        for k in LIMIT:
            print("   %-20s %6.1f C, with pads %6.1f C, limit %d" % (k, r["without_pads_C"][k], r["with_pads_C"][k], LIMIT[k]))
    out["pass"] = not any(r["over_limit"] for r in out["cases"].values())
    with open(os.path.join(HERE, "heat.json"), "w") as f:
        json.dump(out, f, indent=1)
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams["font.family"] = "Segoe UI"
    fig, ax = plt.subplots(1, 2, figsize=(9.6, 4.6), constrained_layout=True, facecolor="#f4f0ea")
    pick = maps[2:4]
    lo, hi = min(np.nanmin(m) for *_, m in pick), max(np.nanmax(m) for *_, m in pick)
    lo -= 12
    for a, (name, pads, m) in zip(ax, pick):
        h = a.imshow(m[::-1, ::-1], cmap="inferno", vmin=lo, vmax=hi, extent=(-27, 27, -27, 27), interpolation="bilinear")
        a.set_title("With thermal pads" if pads else "Without thermal pads", fontsize=13, fontweight="bold")
        a.axis("off")
    c = fig.colorbar(h, ax=ax, shrink=.8)
    c.set_label("Board temperature (°C)")
    c.outline.set_visible(False)
    fig.suptitle(pick[0][0] + ", cover side", fontsize=11, color="#666666")
    fig.savefig(os.path.join(HERE, "heat.png"), dpi=150)
    print("PASS" if out["pass"] else "FAIL")


if __name__ == "__main__":
    main()
