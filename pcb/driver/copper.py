"""Resistance and heat of the driver board's high-current copper, from the real shapes on all six layers.

    python pcb/driver/copper.py        (Python with numpy, scipy and opencv; calls KiCad's own to read the board)

A design rules check only sees whether copper touches, not whether a wide path shrinks to a thread. This does. Adapted from DIY Drone (KD-27/diy-drone).
"""
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
KICAD = r"C:\Program Files\KiCad\10.0\bin\python.exe"
TMP = os.path.join(HERE, "out", "copper.json")
STEP = .1                                       # mm
SHEET = [.00049, .00098, .00098, .00098, .00098, .00049]     # ohm per square: 35 um outside, 17.5 um inside (JLCPCB's standard)
DEPTH = [0, .1, .65, .95, 1.5, 1.6]             # mm from the top, roughly
WARM = 1.25                                     # copper at about 85 C
PLATING = .018                                  # mm of copper inside a via (JLCPCB's minimum average)


def dump():
    import pcbnew
    from pcbnew import ToMM
    b = pcbnew.LoadBoard(os.path.join(HERE, "driver.kicad_pcb"))
    layers = [pcbnew.F_Cu, pcbnew.In1_Cu, pcbnew.In2_Cu, pcbnew.In3_Cu, pcbnew.In4_Cu, pcbnew.B_Cu]
    out = {"shapes": [], "holes": [], "pads": {}}

    def poly(p, n, net, pad=None):
        for i in range(p.OutlineCount()):
            f = lambda o: [(ToMM(o.CPoint(j).x) - 100, 100 - ToMM(o.CPoint(j).y)) for j in range(o.PointCount())]
            out["shapes"].append((n, net, f(p.Outline(i)), [f(p.Hole(i, h)) for h in range(p.HoleCount(i))]))
            if pad:
                out["pads"].setdefault(pad, []).append((n, f(p.Outline(i))))
    for z in b.Zones():
        if not z.GetIsRuleArea():
            for n, k in enumerate(layers):
                if z.IsOnLayer(k):
                    poly(z.GetFilledPolysList(k), n, z.GetNetname())
    for t in list(b.GetTracks()) + list(b.GetPads()):
        pad = "%s.%s" % (t.GetParentFootprint().GetReference(), t.GetNumber()) if t.Type() == pcbnew.PCB_PAD_T else None
        for n, k in enumerate(layers):
            if t.IsOnLayer(k):
                p = pcbnew.SHAPE_POLY_SET()
                t.TransformShapeToPolygon(p, k, 0, pcbnew.FromMM(.01), pcbnew.ERROR_INSIDE)
                poly(p, n, t.GetNetname(), pad)
        d = t.GetDrillValue() if t.Type() == pcbnew.PCB_VIA_T else 0
        if d:
            out["holes"].append((ToMM(t.GetPosition().x) - 100, 100 - ToMM(t.GetPosition().y), ToMM(d), t.GetNetname()))
    with open(TMP, "w") as f:
        json.dump(out, f)


class Copper:
    """The board's copper as a net of small resistors."""

    def __init__(self):
        import numpy as np
        os.makedirs(os.path.dirname(TMP), exist_ok=True)
        subprocess.run([KICAD, os.path.abspath(__file__), "dump"], check=True, stderr=subprocess.DEVNULL)
        with open(TMP) as f:
            self.D = json.load(f)
        self.N = int(54 / STEP)
        self.q = lambda p: np.round((np.array(p) + 27) / STEP * 16 - 8).astype(np.int32)

    def fill(self, p, holes=()):
        import cv2
        import numpy as np
        m = np.zeros((self.N, self.N), np.uint8)
        cv2.fillPoly(m, [self.q(p)] + [self.q(h) for h in holes], 1, cv2.LINE_8, 4)
        return m.astype(bool)

    def mesh(self, net):
        """Copper cells of one net and the conductances between them."""
        import numpy as np
        N, D = self.N, self.D
        cu = np.zeros((6, N, N), bool)
        for n, k, p, h in D["shapes"]:
            if k == net:
                cu[n] |= self.fill(p, h)
        idx = np.full(cu.shape, -1)
        idx[cu] = np.arange(cu.sum())
        I, J, G = [], [], []

        def link(a, b, g):
            ok = (a >= 0) & (b >= 0)
            I.append(a[ok]), J.append(b[ok]), G.append(np.full(ok.sum(), g))
        for n in range(6):
            g = 1 / (SHEET[n] * WARM)
            link(idx[n, 1:].ravel(), idx[n, :-1].ravel(), g), link(idx[n, :, 1:].ravel(), idx[n, :, :-1].ravel(), g)
        for x, y, d, k in D["holes"]:
            if k == net:
                j, i = int((y + 27) / STEP), int((x + 27) / STEP)
                for n in range(5):
                    r = 1.72e-5 * WARM * (DEPTH[n + 1] - DEPTH[n]) / (np.pi * d * PLATING)
                    a, b = idx[n, j - 1:j + 2, i - 1:i + 2].ravel(), idx[n + 1, j - 1:j + 2, i - 1:i + 2].ravel()
                    link(a, b, 1 / r / 9)
        return idx, np.concatenate(I), np.concatenate(J), np.concatenate(G), int(cu.sum())

    def cells(self, idx, name):
        """Cells under one pad."""
        import numpy as np
        k = np.concatenate([idx[n][self.fill(p)] for n, p in self.D["pads"].get(name, [])])
        return k[k >= 0]

    def solve(self, m, held):
        """Voltages when groups of pads are held at given voltages, and the current out of the first group."""
        import numpy as np
        from scipy.sparse import coo_matrix
        from scipy.sparse.linalg import spsolve
        idx, I, J, G, size = m
        fixed = np.full(size, np.nan)
        for group, v in held:
            for name in group:
                fixed[self.cells(idx, name)] = v
        A = coo_matrix((np.concatenate([-G, -G, G, G]), (np.concatenate([I, J, I, J]), np.concatenate([J, I, I, J]))), shape=(size, size)).tocsr()
        A = A + coo_matrix((np.full(size, 1e-6), (range(size), range(size))), shape=(size, size)).tocsr()
        free = np.isnan(fixed)
        v = fixed.copy()
        v[free] = spsolve(A[free][:, free], -A[free][:, ~free] @ fixed[~free])
        amps = (G * np.abs(v[I] - v[J]))[(v[I] == held[0][1]) != (v[J] == held[0][1])].sum()
        return v, amps


def main():
    c = Copper()

    def path(net, start, end):
        """Resistance between two groups of pads (ohm)."""
        return 1 / c.solve(c.mesh(net), ((start, 1.), (end, 0.)))[1]

    rows = []
    rms, dc = 8 / 2 ** .5, 5.0                       # peak torque: 8 A peak in each wire, 5 A from the supply (sizing.py)
    ups, lows, shunts = ["Q1.5", "Q3.5", "Q5.5"], ["R101.2", "R201.2", "R301.2"], ["R101", "R201", "R301"]
    for i, p in enumerate("ABC"):
        hi, lo, pad = "Q%d" % (2 * i + 1), "Q%d" % (2 * i + 2), "J%d.1" % (i + 3)
        rows.append(("phase %s, upper transistor to wire" % p, path("/PH_" + p, ["%s.%d" % (hi, j) for j in (1, 2, 3)], [pad]), rms * .7))
        rows.append(("phase %s, lower transistor to wire" % p, path("/PH_" + p, [lo + ".5"], [pad]), rms * .7))
        rows.append(("phase %s, lower transistor to resistor" % p, path("/SP" + p, ["%s.%d" % (lo, j) for j in (1, 2, 3)], [shunts[i] + ".1"]), rms * .7))
        rows.append(("phase %s, supply + to upper transistor" % p, path("/VBUS", ["J1.1"], [ups[i]]), dc / 2))
        rows.append(("phase %s, resistor to supply -" % p, path("/GND", ["J2.1"], [lows[i]]), dc / 2))
    print("%-42s %10s %8s %8s" % ("Copper path", "resistance", "current", "heat"))
    for what, q_, i in rows:
        print("%-42s %7.2f mR %6.1f A %6.3f W" % (what, q_ * 1000, i, q_ * i * i))
    total = sum(q_ * i * i for _, q_, i in rows)
    print("All copper paths together: %.2f W" % total)
    with open(os.path.join(HERE, "copper_check.json"), "w") as f:
        json.dump(dict(paths_mohm={w: round(q_ * 1000, 2) for w, q_, _ in rows}, total_W_at_8A=round(total, 2)), f, indent=1)
    bad = [w for w, q_, i in rows if not q_ < .005]
    print("PASS" if not bad else "FAIL, over 5 milliohm: %s" % bad)

if __name__ == "__main__":
    dump() if "dump" in sys.argv else main()
