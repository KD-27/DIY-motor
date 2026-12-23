"""2D magnetic simulation of the 12-slot / 14-pole outrunner, using FEMM.

Run:  ~/.venvs/diy-motor/Scripts/python.exe sim/motor_fem.py
Writes sim/results/magnetics.json and magnetics.png.
"""
import json
import math
import multiprocessing as mp
import tempfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).parent
OUT = HERE / "results"

# ---- Design (mm, degrees) ----
P = dict(
    slots=12, poles=14, stack=15.0,
    r_bore=8.0,          # stator inner radius (bearing tube)
    r_slot=12.5,         # slot bottom
    r_stator=24.3,       # stator outer radius
    tooth_w=5.0, tip_h=1.0, tip_slope=0.9, slot_open=2.5,
    r_mag_in=25.0,       # 0.7 mm air gap
    r_mag_out=27.5, r_rotor=30.0, pole_arc=0.85,
    Br=1.21, mu_r=1.05,  # N42SH at about 80 C
    turns=15, fill=0.40,
)
PP = P["poles"] // 2
R_IN = P["r_stator"] + (P["r_mag_in"] - P["r_stator"]) / 3
R_OUT = P["r_stator"] + 2 * (P["r_mag_in"] - P["r_stator"]) / 3
R_FAR = 38.0


def winding():
    """(phase, sign) of the coil on each tooth, from the star of slots."""
    axes = [("A", 1, 0), ("C", -1, 60), ("B", 1, 120),
            ("A", -1, 180), ("C", 1, 240), ("B", -1, 300)]
    out = []
    for k in range(P["slots"]):
        a = (PP * 360 / P["slots"] * k + 15) % 360
        out.append(min(axes, key=lambda x: abs((a - x[2] + 180) % 360 - 180))[:2])
    return out


def pol(r, deg):
    return r * math.cos(math.radians(deg)), r * math.sin(math.radians(deg))


def build(path):
    import femm
    p = P
    femm.newdocument(0)
    femm.mi_probdef(0, "millimeters", "planar", 1e-8, p["stack"], 25)
    femm.mi_smartmesh(0)
    for m in ("Air", "M-19 Steel", "1018 Steel"):
        femm.mi_getmaterial(m)
    femm.mi_addmaterial("Copper", 1, 1, 0, 0, 58)
    femm.mi_addmaterial("Magnet", p["mu_r"], p["mu_r"],
                        p["Br"] / (4e-7 * math.pi * p["mu_r"]), 0, 0)
    for c in "ABC":
        femm.mi_addcircprop(c, 0, 1)
    femm.mi_addboundprop("zero", 0, 0, 0, 0, 0, 0, 0, 0, 0)
    femm.mi_addboundprop("age", 0, 0, 0, 0, 0, 0, 0, 0, 6, 0, 0)

    def line(a, b):
        for q in (a, b):
            femm.mi_addnode(*q)
        femm.mi_addsegment(*a, *b)

    def arc(r, a0, a1, seg, prop=None):
        q0, q1 = pol(r, a0), pol(r, a1)
        for q in (q0, q1):
            femm.mi_addnode(*q)
        femm.mi_addarc(*q0, *q1, a1 - a0, seg)
        if prop:
            femm.mi_selectarcsegment(*pol(r, (a0 + a1) / 2))
            femm.mi_setarcsegmentprop(seg, prop, 0, 0)
            femm.mi_clearselected()

    def circle(r, seg, prop=None):
        arc(r, 0, 180, seg, prop)
        arc(r, 180, 360, seg, prop)

    def label(r, a, mat, size, circ="<None>", mag=0, turns=0):
        q = pol(r, a)
        femm.mi_addblocklabel(*q)
        femm.mi_selectlabel(*q)
        femm.mi_setblockprop(mat, 0, size, circ, mag, 0, turns)
        femm.mi_clearselected()

    # Stator
    pitch = 360 / p["slots"]
    circle(p["r_bore"], 5)
    rs, r1 = p["r_stator"], p["r_stator"] - p["tip_h"]
    r2, r3 = r1 - p["tip_slope"], p["r_slot"]
    half = lambda r, w: math.degrees(math.asin(w / 2 / r))
    for k in range(p["slots"]):
        t, c = k * pitch, (k + 0.5) * pitch            # tooth and slot centres
        o0, o1 = half(rs, p["slot_open"]), half(r1, p["slot_open"])
        for s in (-1, 1):
            flank = lambda r: c + s * (pitch / 2 - half(r, p["tooth_w"]))
            line(pol(rs, c + s * o0), pol(r1, c + s * o1))
            line(pol(r1, c + s * o1), pol(r2, flank(r2)))
            line(pol(r2, flank(r2)), pol(r3, flank(r3)))
            line(pol(r1, c + s * o1), pol(r1 * math.cos(math.radians(o1)), c))
        b = pitch / 2 - half(r3, p["tooth_w"])
        arc(r3, c - b, c, 2)
        arc(r3, c, c + b, 2)
        line(pol(r3, c), pol(r1 * math.cos(math.radians(o1)), c))
        arc(rs, t - pitch / 2 + o0, t + pitch / 2 - o0, 0.5)
    for k, (ph, sg) in enumerate(winding()):
        for s in (-1, 1):
            label((r2 + r3) / 2 + 2, (k + s * 0.42) * pitch, "Copper", 1.0, ph, 0,
                  s * sg * p["turns"])
    label((p["r_bore"] + r3) / 2, 0, "M-19 Steel", 0.9)
    label(0, 0, "Air", 3)

    # Air gap: a rotating "air gap element" sits between R_IN and R_OUT
    circle(R_IN, 0.5, "age")
    circle(R_OUT, 0.5, "age")
    label((rs + R_IN) / 2, 0, "Air", 0.25)
    label((R_IN + R_OUT) / 2, 0, "<No Mesh>", 0)

    # Rotor
    pole = 360 / p["poles"]
    h = pole * p["pole_arc"] / 2
    for k in range(p["poles"]):
        a = k * pole
        arc(p["r_mag_in"], a - h, a + h, 0.5)
        arc(p["r_mag_out"], a - h, a + h, 1)
        arc(p["r_mag_out"], a + h, a + pole - h, 1)
        for s in (-1, 1):
            line(pol(p["r_mag_in"], a + s * h), pol(p["r_mag_out"], a + s * h))
        label((p["r_mag_in"] + p["r_mag_out"]) / 2, a, "Magnet", 0.7, mag=a + 180 * (k % 2))
    label((R_OUT + p["r_mag_in"]) / 2, 0, "Air", 0.25)
    label((p["r_mag_out"] + p["r_rotor"]) / 2, 3, "1018 Steel", 0.7)
    circle(p["r_rotor"], 2)
    circle(R_FAR, 3, "zero")
    label((p["r_rotor"] + R_FAR) / 2, 3, "Air", 2)
    femm.mi_saveas(str(path))


def worker(job):
    """Solve a list of (rotor angle, currents) and return measurements."""
    import femm
    path, points, probe = job
    femm.openfemm(1)
    femm.opendocument(str(path))
    femm.mi_saveas(str(path.with_name(f"w{mp.current_process().pid}_{path.name}")))
    rows = []
    for ang, cur in points:
        femm.mi_modifyboundprop("age", 11, ang)
        for c, i in zip("ABC", cur):
            femm.mi_modifycircprop(c, 1, i)
        femm.mi_analyze(1)
        femm.mi_loadsolution()
        row = dict(torque=femm.mo_gapintegral("age", 0),
                   flux=[femm.mo_getcircuitproperties(c)[2] for c in "ABC"])
        if probe:
            row["B_tooth"] = max(math.hypot(*femm.mo_getb(*pol(18, 30 * k))) for k in range(12))
            row["B_stator_yoke"] = max(math.hypot(*femm.mo_getb(*pol(10.3, 15 + 30 * k))) for k in range(12))
            row["B_rotor_yoke"] = max(math.hypot(*femm.mo_getb(*pol(28.8, a))) for a in range(0, 360, 2))
            femm.mo_selectblock(*pol(18.7, 0.42 * 30))
            row["half_slot_area"] = femm.mo_blockintegral(5) * 1e6
            femm.mo_clearblock()
        rows.append(row)
        femm.mo_close()
    femm.closefemm()
    return rows


def solve(pool, path, points, n, probe=False):
    parts = [list(range(i, len(points), n)) for i in range(n)]
    parts = [q for q in parts if q]
    res = pool.map(worker, [(path, [points[i] for i in q], probe) for q in parts], 1)
    out = [None] * len(points)
    for q, r in zip(parts, res):
        for i, row in zip(q, r):
            out[i] = row
    return out


def main():
    import femm
    OUT.mkdir(exist_ok=True)
    tmp = Path(tempfile.mkdtemp(prefix="femm_motor_"))
    model = tmp / "motor.fem"
    femm.openfemm(1)
    build(model)
    femm.closefemm()
    n = min(6, max(1, mp.cpu_count() - 2))
    with mp.Pool(n) as pool:
        # 1. No current: flux linkage over one electrical cycle
        ang = np.arange(12) * (360 / PP / 12)
        oc = solve(pool, model, [(a, (0, 0, 0)) for a in ang], n)
        th = np.radians(PP * ang)
        flux = np.array([r["flux"] for r in oc])
        ph = 2 / len(ang) * (flux * np.exp(-1j * th)[:, None]).sum(0)
        lam, phi = float(abs(ph).mean()), np.angle(ph)

        # Torque-producing currents: in phase with the back-EMF
        cur = lambda a, i: tuple(float(x) for x in -i * np.sin(math.radians(PP * a) + phi))

        cog_a = np.linspace(0, 360 / 84, 12, endpoint=False)
        rip_a = np.linspace(0, 360 / PP / 6, 12, endpoint=False)
        levels = [2, 5, 8, 12, 16, 24]
        pts = ([(a, (0, 0, 0)) for a in cog_a] + [(a, cur(a, 5.0)) for a in rip_a]
               + [(a, cur(a, i)) for i in levels for a in rip_a[::4]])
        r = solve(pool, model, pts, n, probe=True)
    cog = np.array([x["torque"] for x in r[:12]])
    rip = np.array([x["torque"] for x in r[12:24]])
    lev = np.array([x["torque"] for x in r[24:]]).reshape(len(levels), -1).mean(1)
    sign = float(np.sign(rip.mean()))
    rip, lev = rip * sign, lev * sign

    # Winding resistance, hot (80 C)
    area = r[0]["half_slot_area"]
    wire = area * P["fill"] / P["turns"]
    turn_len = 2 * (P["stack"] + P["tooth_w"]) + math.pi * 3.3
    R80 = 1.72e-8 * (1 + 0.00393 * 60) * 4 * P["turns"] * turn_len * 1e-3 / (wire * 1e-6)

    res = dict(
        parameters=P, winding=[f"{a}{'+' if s > 0 else '-'}" for a, s in winding()],
        flux_linkage_mWb=lam * 1e3,
        phase_flux_spread_pct=float(np.ptp(abs(ph)) / lam * 100),
        phase_angles_deg=[float(x) for x in np.degrees(phi)],
        no_load_rpm_24V=24 / math.sqrt(3) / lam / PP * 60 / (2 * math.pi),
        torque_formula_5A=1.5 * PP * lam * 5,
        torque_fem_5A=float(rip.mean()),
        ripple_pk_pk_pct_5A=float(np.ptp(rip) / rip.mean() * 100),
        cogging_pk_pk_mNm=float(np.ptp(cog) * 1e3),
        half_slot_area_mm2=area, wire_copper_mm2=wire,
        phase_resistance_80C_ohm=R80,
        torque_curve=[dict(amps_peak=i, torque_Nm=float(t), copper_loss_W=1.5 * i * i * R80,
                           current_density_Arms_mm2=i / math.sqrt(2) / wire)
                      for i, t in zip(levels, lev)],
        B_no_load={k: max(x[k] for x in r[:12]) for k in ("B_tooth", "B_stator_yoke", "B_rotor_yoke")},
        B_at_8A={k: max(x[k] for x in r[30:33]) for k in ("B_tooth", "B_stator_yoke", "B_rotor_yoke")},
    )
    (OUT / "magnetics.json").write_text(json.dumps(res, indent=2))

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 3, figsize=(13, 3.8), constrained_layout=True)
    for i, c in enumerate("ABC"):
        ax[0].plot(ang, flux[:, i] * 1e3, "o-", ms=3, label=f"Phase {c}")
    ax[0].set(title="Flux linkage, no current", xlabel="Rotor angle (deg)", ylabel="mWb")
    ax[0].set_ylim(-7, 9.5)
    ax[0].legend(frameon=False, ncol=3, loc="upper center")
    ax[1].plot(cog_a, cog * 1e3, "o-", ms=3)
    ax[1].set(title="Cogging torque", xlabel="Rotor angle (deg)", ylabel="mNm")
    ax[2].plot([0, *levels], [0, *lev], "o-", ms=3, label="Simulated")
    ax[2].plot([0, 24], [0, 1.5 * PP * lam * 24], "--", color="gray", label="No saturation")
    ax[2].set(title="Torque vs current", xlabel="Phase current (A peak)", ylabel="Nm")
    ax[2].legend(frameon=False)
    for a in ax:
        a.grid(alpha=0.25)
        a.spines[["top", "right"]].set_visible(False)
    fig.savefig(OUT / "magnetics.png", dpi=130)
    print(json.dumps({k: v for k, v in res.items() if k != "parameters"}, indent=1))


if __name__ == "__main__":
    main()
