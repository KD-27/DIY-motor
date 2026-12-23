"""Losses, efficiency and temperatures of the motor.

1. FEMM gives the changing magnetic field in the steel and magnets, with and without current.
2. Those fields give the losses at any speed.
3. A simple heat network gives temperatures and the continuous current.

The driver board's heat (pcb/driver/heat.py) also leaves through the motor's base, so it is included.

Run motor_fem.py first, then:  python sim/motor_losses.py
Writes sim/results/losses.json and losses.png.  --heat reuses the saved fields.
"""
import json
import math
import multiprocessing as mp
import sys
import tempfile
from pathlib import Path

import numpy as np

from motor_fem import OUT, P, PP, build, pol

RHO_FE = 7600.0                        # kg/m3
STACKING = 0.95                        # steel share of the laminated core
# Core steel: NO20-13, 0.20 mm, at most 13 W/kg at 1.0 T and 400 Hz (thyssenkrupp powercore 020-130Y320).
# The eddy part is the textbook value for 0.20 mm sheet; the rest is counted as hysteresis,
# which errs on the high side below 400 Hz.
K_EDDY = math.pi ** 2 * (0.2e-3) ** 2 / (6 * 52e-8 * RHO_FE)
K_HYST = (13 - K_EDDY * 400 ** 2) / 400
BUILD = 1.5                            # allowance for cutting and stacking
SIGMA_MAG, SIGMA_RING = 0.67e6, 5.8e6  # S/m
AMPS = 8.0
FIELDS = OUT.parent / "out" / "fields.npz"


def stator_points():
    """(x, y, area mm2) samples of the steel around one tooth."""
    pts = []
    w, r3 = P["tooth_w"], P["r_slot"]
    top = P["r_stator"] - P["tip_h"] - P["tip_slope"]
    for r in np.linspace(r3, top, 9)[:-1] + (top - r3) / 16:             # tooth
        for y in (np.arange(5) + 0.5) * w / 5 - w / 2:
            pts.append((r, y, (top - r3) / 8 * w / 5))
    ring = lambda r, dr, half, n: [(*pol(r, a), 2 * half / n * math.pi / 180 * r * dr)
                                   for a in (np.arange(n) + 0.5) * 2 * half / n - half]
    dr = (r3 - P["r_bore"]) / 4
    for i in range(4):                                                   # inner ring
        pts += ring(P["r_bore"] + (i + 0.5) * dr, dr, 15, 8)
    pts += ring(P["r_stator"] - 0.5, 1.0, 11.8, 12)                      # tooth tip
    return pts


def rotor_points():
    mags, pole = [], 360 / P["poles"]
    h = pole * P["pole_arc"] / 2
    for k in range(P["poles"]):
        for r in (25.4, 26.25, 27.1):
            for a in (np.arange(8) + 0.5) * 2 * h / 8 - h:
                mags.append(pol(r, k * pole + a))
    ring = [pol(r, a) for r in (27.9, 28.75, 29.6) for a in np.arange(120) * 3 + 0.7]
    return mags, ring


def worker(job):
    import femm
    path, points = job
    femm.openfemm(1)
    femm.opendocument(str(path))
    femm.mi_saveas(str(path.with_name(f"w{mp.current_process().pid}.fem")))
    st = stator_points()
    mags, ring = rotor_points()
    out = []
    for kind, ang, cur in points:
        femm.mi_modifyboundprop("age", 11, ang)
        for c, i in zip("ABC", cur):
            femm.mi_modifycircprop(c, 1, i)
        femm.mi_analyze(1)
        femm.mi_loadsolution()
        if kind == "stator":
            out.append((np.array([femm.mo_getb(x, y) for x, y, _ in st]),
                        np.array([femm.mo_getcircuitproperties(c)[2] for c in "ABC"])))
        else:
            out.append((np.array([femm.mo_geta(x, y) for x, y in mags]),
                        np.array([femm.mo_geta(x, y) for x, y in ring])))
        femm.mo_close()
    femm.closefemm()
    return out


def fields(phi, n=12):
    """Stator fields over half an electrical cycle; rotor fields over one slot pitch."""
    import femm
    model = Path(tempfile.mkdtemp(prefix="femm_loss_")) / "motor.fem"
    femm.openfemm(1)
    build(model)
    femm.closefemm()
    pts = []
    for i in (0.0, AMPS):
        for kind, span in (("stator", 180 / PP), ("rotor", 360 / P["slots"])):
            for a in np.arange(n) * span / n:
                pts.append((kind, float(a), tuple(float(x) for x in -i * np.sin(math.radians(PP * a) + phi))))
    w = min(6, max(1, mp.cpu_count() - 2))
    parts = [list(range(k, len(pts), w)) for k in range(w)]
    with mp.Pool(w) as pool:
        res = pool.map(worker, [(model, [pts[j] for j in q]) for q in parts], 1)
    out = [None] * len(pts)
    for q, r in zip(parts, res):
        for j, x in zip(q, r):
            out[j] = x
    d = {}
    for j, name in enumerate(("st0", "rt0", "st8", "rt8")):
        block = out[j * n:(j + 1) * n]
        d[name + "_a"] = np.array([b[0] for b in block])
        d[name + "_b"] = np.array([b[1] for b in block])
    FIELDS.parent.mkdir(exist_ok=True)
    np.savez_compressed(FIELDS, **d)


def spectrum(x):
    return 2 * np.abs(np.fft.rfft(x, axis=0)) / len(x)


def losses_at(d, tag, rpm):
    """Steel, magnet and rotor-ring loss in watts at a speed."""
    f, L = rpm / 60 * PP, P["stack"] * 1e-3
    # Steel: half cycle, then its mirror image
    B = spectrum(np.concatenate([d[f"st{tag}_a"], -d[f"st{tag}_a"]]))
    h = np.arange(len(B))[:, None]
    B2 = (B ** 2).sum(2)
    kg = np.array([p[2] for p in stator_points()]) * 1e-6 * L * RHO_FE * STACKING * P["slots"]
    steel = BUILD * float(((K_HYST * f * h + K_EDDY * (f * h) ** 2) * B2 * kg).sum())
    # Magnets and ring: currents driven by the changing field, assumed free to flow (upper limit)
    w = 2 * math.pi * rpm / 60 * P["slots"]
    def eddy(A, sigma, area):
        A = A - A.mean(-1, keepdims=True)
        s = spectrum(A)
        k = np.arange(len(s)).reshape(-1, *[1] * (A.ndim - 1))
        return sigma * L * area * float((0.5 * ((k * w * s) ** 2).sum(0)).mean())
    A_mag = math.pi * (P["r_mag_out"] ** 2 - P["r_mag_in"] ** 2) * P["pole_arc"] * 1e-6
    A_ring = math.pi * (P["r_rotor"] ** 2 - P["r_mag_out"] ** 2) * 1e-6
    m = d[f"rt{tag}_a"].reshape(len(d[f"rt{tag}_a"]), P["poles"], -1)
    return steel, eddy(m, SIGMA_MAG, A_mag), eddy(d[f"rt{tag}_b"], SIGMA_RING, A_ring)


# ---- Heat ----
AMBIENT, T_WIND, T_MAG = 25.0, 120.0, 80.0
R_WIND_CORE = 0.5e-3 / (0.2 * 4.7e-3)      # 0.5 mm of slot insulation and resin
R_CORE_BASE = 1.1                           # press fit and aluminium bearing tube
R_GAP = 0.7e-3 / (0.028 * 2 * math.pi * 24.65e-3 * P["stack"] * 1e-3)
MOUNTS = {"Standing alone": 1 / (10 * 5.5e-3),
          "On a 100 x 100 mm aluminium plate": 1 / (10 * 0.02) + 0.3}


def r_rotor(rpm):
    return 1 / ((10 + 20 * min(1, rpm / 2000)) * 7.5e-3)   # still air 10, up to 30 W/m2K spinning


def board_heat():
    """Heat of the driver board (W) against current and speed."""
    sys.path.insert(0, str(OUT.parent.parent / "pcb" / "driver"))
    from heat import powers
    i, rpm = np.arange(0, 17, 1.0), np.arange(0, 3500, 500.0)
    w = np.array([[sum(powers(a, n).values()) for n in rpm] for a in i])

    def at(a, n):
        k = min(int(n // 500), len(rpm) - 2)
        f = n / 500 - k
        return float(np.interp(a, i, w[:, k]) * (1 - f) + np.interp(a, i, w[:, k + 1]) * f)
    return at


def temps(amps, rpm, r_mount, R80, loss, board):
    """Winding, core, base and rotor temperature."""
    g = lambda r: 1 / r
    G = np.zeros((4, 4))
    for i, j, r in ((0, 1, R_WIND_CORE), (1, 2, R_CORE_BASE), (1, 3, R_GAP)):
        G[i, i] += g(r); G[j, j] += g(r); G[i, j] -= g(r); G[j, i] -= g(r)
    G[2, 2] += g(r_mount)
    G[3, 3] += g(r_rotor(rpm))
    steel, rotor = loss(amps, rpm)
    a = 0.00393
    # copper loss rises with winding temperature: P = P80 * (1 + a (T - 80)), written from a 20 C base
    p20 = 1.5 * amps ** 2 * R80 / (1 + a * 60)
    G[0, 0] -= p20 * a
    q = np.array([p20 * (1 + a * (AMBIENT - 20)), steel, board(amps, rpm), rotor])
    if np.linalg.eigvalsh(G).min() <= 0:
        return np.full(4, np.inf)                          # thermal runaway
    return AMBIENT + np.linalg.solve(G, q)


def main():
    mag = json.loads((OUT / "magnetics.json").read_text())
    lam, R80 = mag["flux_linkage_mWb"] * 1e-3, mag["phase_resistance_80C_ohm"]
    phi = np.radians(mag["phase_angles_deg"])
    if "--heat" not in sys.argv:
        fields(phi)
    d = np.load(FIELDS)

    th = np.radians(PP * np.arange(12) * 180 / PP / 12)[:, None] + phi
    q = lambda f: float((-2 / 3 * (f * np.sin(th)).sum(1)).mean())
    Lq = (q(d["st8_b"]) - q(d["st0_b"])) / AMPS
    kt = 1.5 * PP * lam

    def max_rpm(i):
        rpm = np.arange(0, 3100, 10.0)
        we = rpm / 60 * 2 * math.pi * PP
        ok = np.hypot(we * lam + i * R80, we * Lq * i) <= 0.95 * 24 / math.sqrt(3)
        return float(rpm[ok].max())

    grid = {r: (losses_at(d, 0, r), losses_at(d, 8, r)) for r in range(0, 3200, 50)}

    def loss(i, rpm):
        a, b = (np.array(x) for x in grid[int(round(rpm / 50) * 50)])
        v = a + (b - a) * (i / AMPS) ** 2
        return float(v[0]), float(v[1] + v[2])

    board = board_heat()

    def cont(rpm, rm):
        best = 0.0
        for i in np.arange(0.1, 16, 0.05):
            t = temps(i, rpm, rm, R80, loss, board)
            if t[0] > T_WIND or t[3] > T_MAG or rpm > max_rpm(i):
                break
            best = float(i)
        return best

    points = []
    for i, rpm in ((5, 1000), (5, 2000), (8, 1000), (8, 2000)):
        s, m, r = np.array(idle := losses_at(d, 0, rpm)) + \
            (np.array(losses_at(d, 8, rpm)) - idle) * (i / AMPS) ** 2
        cu, out = 1.5 * i * i * R80, kt * i * rpm / 60 * 2 * math.pi
        shaft = out - s - m - r
        points.append(dict(amps_peak=i, rpm=rpm, torque_Nm=kt * i, shaft_power_W=shaft, copper_W=cu,
                           steel_W=s, magnets_W=m, rotor_ring_W=r, board_W=board(i, rpm), efficiency_pct=100 * shaft / (out + cu),
                           temps_C={k: dict(zip(("winding", "core", "base", "rotor"),
                                                map(float, temps(i, rpm, rm, R80, loss, board))))
                                    for k, rm in MOUNTS.items()}))
    speeds = [0, 500, 1000, 1500, 2000, 2500]
    curve = {k: [cont(r, rm) for r in speeds] for k, rm in MOUNTS.items()}
    res = dict(inductance_q_mH=Lq * 1e3, torque_per_amp=kt,
               max_rpm={f"{i}A": max_rpm(i) for i in (0, 5, 8)}, points=points,
               continuous=dict(ambient_C=AMBIENT, winding_limit_C=T_WIND, magnet_limit_C=T_MAG, rpm=speeds,
                               amps_peak=curve, torque_Nm={k: [kt * i for i in v] for k, v in curve.items()}),
               core_mass_g=float(sum(p[2] for p in stator_points()) * 1e-6 * P["stack"] * 1e-3
                                 * RHO_FE * STACKING * P["slots"] * 1e3))
    (OUT / "losses.json").write_text(json.dumps(res, indent=2))

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(11, 4), constrained_layout=True)
    names = [f"{p['amps_peak']} A\n{p['rpm']} rpm" for p in points]
    base = np.zeros(len(points))
    for key, lab in (("copper_W", "Copper"), ("steel_W", "Core steel"), ("magnets_W", "Magnets"),
                     ("rotor_ring_W", "Rotor ring"), ("board_W", "Driver board")):
        v = np.array([p[key] for p in points])
        ax[0].bar(names, v, 0.6, bottom=base, label=lab)
        base += v
    ax[0].set(title="Where the heat comes from", ylabel="W")
    ax[0].legend(frameon=False)
    ax[1].axhspan(0.3, 0.5, color="gray", alpha=0.15, label="Target")
    for k, v in curve.items():
        ax[1].plot(speeds, [kt * i for i in v], "o-", ms=4, label=k)
    ax[1].set(title="Continuous torque", xlabel="Speed (rpm)", ylabel="Nm", ylim=(0, None))
    ax[1].legend(frameon=False)
    for a in ax:
        a.grid(alpha=0.25, axis="y")
        a.spines[["top", "right"]].set_visible(False)
    fig.savefig(OUT / "losses.png", dpi=130)
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
