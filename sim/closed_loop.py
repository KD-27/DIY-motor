"""Tests the finished motor in closed loop: the board's control code, the driver, the sensors and the load, all together.

    python sim/closed_loop.py        about a minute; writes results/closed_loop.json and .png
"""
import json
import math
import os
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from motor_sim import FAULTS, HZ, KT, LOSS, MAG, MODES, ROOT, TAU, Motor, ready

OUT = ROOT / "sim/results"
RPM = 60 / TAU
CLAMP = 5.                                                     # Nm of friction: holds the shaft still


def settle(t, y, target, band):
    """Time after which y stays within band of the target."""
    out = np.nonzero(abs(y - target) > band)[0]
    return float(t[min(out[-1] + 1, len(t) - 1)] - t[0]) if len(out) else 0.


def part(m, n, *names):
    d = m.data()
    return [d["t"][n:] - d["t"][n]] + [d[k][n:] for k in names]


# --- 1. Does the model agree with the magnetic design? ---
def agree_torque():
    m = ready(perfect=True)
    m.m.dof_frictionloss[0] = CLAMP
    rows = []
    for p in MAG["torque_curve"][:3]:
        m.torque_cmd(p["amps_peak"] * KT)
        m.run(.02)
        q = m.data()
        rows.append(dict(amps=p["amps_peak"], measured_amps=round(float(q["iq"][-20:].mean()), 3), closed_loop_Nm=round(float(q["torque"][-20:].mean()), 4), magnetic_design_Nm=round(p["torque_Nm"], 4)))
    return rows


def agree_speed(amps, driver_losses):
    m = ready(perfect=True)
    if not driver_losses:                                      # as the magnetic design assumed: ideal transistors, no friction
        m.R, m.dead = MAG["phase_resistance_80C_ohm"], 0
        m.m.dof_frictionloss[0] = m.m.dof_damping[0] = 0
    m.s.speed_limit = 400
    m.speed(400)
    m.run(.3)
    m.load = -amps * KT + (m.drag_at(280) if amps and driver_losses else 0)      # the load that leaves this current in the windings
    m.run(.5)
    d = m.data()
    calculated = round(LOSS["max_rpm"]["%dA" % amps])
    return dict(amps=amps, driver_losses=driver_losses, measured_amps=round(float(d["iq"][-500:].mean()), 2), closed_loop_rpm=round(float(d["speed"][-500:].mean() * RPM)), magnetic_design_rpm=calculated)


# --- 2. Steps ---
def step_torque():
    m = ready()
    m.m.dof_frictionloss[0] = CLAMP
    m.every = 1
    m.torque_cmd(0)
    m.run(.002)
    n = len(m.log)
    m.torque_cmd(.33)
    m.run(.01)
    t, y = part(m, n, "torque")
    smooth = np.convolve(y, np.ones(4) / 4, "same")
    rise = float(t[np.argmax(smooth > .9 * .33)] - t[np.argmax(smooth > .1 * .33)])
    return dict(target_Nm=.33, rise_ms=round(rise * 1e3, 2), reached_ms=round(float(t[np.argmax(smooth > .9 * .33)]) * 1e3, 2), final_Nm=round(float(y[-80:].mean()), 4), overshoot_pct=round(float(smooth[:-4].max() / .33 - 1) * 100, 1)), \
        dict(t=(t * 1e3).tolist(), y=y.tolist(), target=.33)


def step_speed():
    m = ready()
    m.speed(0)
    m.run(.02)
    n = len(m.log)
    m.speed(200)
    m.run(.25)
    t, y = part(m, n, "speed")
    return dict(target_rpm=round(200 * RPM), settled_ms=round(settle(t, y, 200, 4) * 1e3), overshoot_pct=round(float(y.max() / 200 - 1) * 100, 1), error_rpm=round(float(y[-150:].mean() - 200) * RPM, 1),
                ripple_rpm=round(float(y[-150:].std()) * RPM, 1)), dict(t=(t * 1e3).tolist(), y=(y * RPM).tolist(), target=200 * RPM)


def step_position():
    m = ready()
    p = m.s.position
    m.position(p)
    m.run(.1)
    n = len(m.log)
    m.position(p + TAU / 4)
    m.run(.4)
    t, y = part(m, n, "angle")
    y = np.degrees(y - p)
    return dict(target_deg=90, settled_ms=round(settle(t, y, 90, 1) * 1e3), overshoot_deg=round(float(max(0, y.max() - 90)), 2), error_deg=round(float(y[-100:].mean() - 90), 2)), dict(t=(t * 1e3).tolist(), y=y.tolist(), target=90)


# --- 3. Load changes ---
def load_speed():
    m = ready()
    m.speed(200)
    m.run(.25)
    n = len(m.log)
    m.run(.02)
    m.load = -.3
    m.run(.15)
    m.load = 0
    m.run(.15)
    t, y = part(m, n, "speed")
    on = (t > .02) & (t < .17)
    return dict(load_Nm=.3, dip_rpm=round(float(200 - y[on].min()) * RPM), back_ms=round(settle(t[on], y[on], 200, 4) * 1e3), highest_V=round(float(m.data()["volts"][n:].max()), 1)), dict(t=(t * 1e3).tolist(), y=(y * RPM).tolist(), target=200 * RPM)


def load_position():
    m = ready()
    p = m.s.position
    m.position(p)
    m.run(.3)
    n = len(m.log)
    m.run(.02)
    m.load = -.3
    m.run(.3)
    t, y = part(m, n, "angle")
    y = np.degrees(y - p)
    on = t > .02
    return dict(load_Nm=.3, pushed_deg=round(float(abs(y[on]).max()), 1), back_ms=round(settle(t[on], y[on], 0, 1) * 1e3), error_deg=round(float(y[-100:].mean()), 2)), dict(t=(t * 1e3).tolist(), y=y.tolist(), target=0)


# --- 4. Sensor errors ---
def errors(job):
    """One motor with its own random sensor errors. size 1 is what we expect; larger sizes look for the limit."""
    seed, size, lost = job
    try:
        m = ready(seed=seed, sensor=size)
    except AssertionError as e:
        return dict(seed=seed, size=size, ok=False, why=str(e))
    m.lost = lost
    keep = m.m.dof_frictionloss[0]
    m.m.dof_frictionloss[0] = CLAMP
    worst = 0
    start = m.theta
    for k in range(3):                                         # torque at three rotor angles
        m.d.qpos[0] = start + k * .15
        m.old_angle = m.sensor_angle()
        m.s.started = 0
        m.torque_cmd(.33)
        m.run(.012)
        worst = max(worst, abs(float(m.data()["torque"][-12:].mean()) / .33 - 1))
    m.m.dof_frictionloss[0] = keep
    m.speed(100)
    m.run(.35)
    v = m.data()["speed"][-600:]
    gaps = []
    p = m.s.position
    for k in range(4):                                         # position at four places round the turn
        m.position(p + 3 + k * TAU / 4)
        m.run(.35)
        gaps.append(math.degrees(np.mean(m.data()["angle"][-200:]) - m.s.position_ref))
    return dict(seed=seed, size=size, lost=lost, ok=m.s.mode == MODES.index("position"), why=FAULTS[m.s.fault], torque_error_pct=round(worst * 100, 1), speed_error_rpm=round(float(abs(v.mean() - 100)) * RPM, 1),
                speed_ripple_rpm=round(float(v.std()) * RPM, 1), position_error_deg=round(max(map(abs, gaps)), 2))


# --- 5. Lifting a weight, with the control code told about the load's inertia or not ---
def lift(told):
    m = ready(arm=(.1, .2))
    m.s.inertia = m.inertia * told
    p = m.s.position
    m.position(p)
    m.run(.4)
    n = len(m.log)
    m.position(p + math.pi)
    m.run(1.2)
    t, y = part(m, n, "angle")
    y = np.degrees(y - p)
    return dict(told=told, settled_ms=round(settle(t, y, 180, 2) * 1e3), overshoot_deg=round(float(max(0, y.max() - 180)), 1), error_deg=round(float(y[-500:].mean() - 180), 2), shake_deg=round(float(y[-500:].std()), 3))


def run(job):
    f, a = job
    return f, globals()[f](*a)


def main():
    seeds = range(1, 9)
    jobs = [("agree_torque", ()), *[("agree_speed", (a, k)) for a in (0, 5, 8) for k in (False, True)], ("step_torque", ()), ("step_speed", ()), ("step_position", ()), ("load_speed", ()), ("load_position", ()),
            *[("lift", (k,)) for k in (.5, 1, 2)], *[("errors", ((s, 1, 0),)) for s in seeds], *[("errors", ((s, z, 0),)) for z in (2, 4) for s in (1, 2, 3)], ("errors", ((1, 1, .05),))]
    if len(sys.argv) > 1:
        jobs = [j for j in jobs if sys.argv[1] in j[0]]
    got = {}
    with ProcessPoolExecutor(max(1, min(8, (os.cpu_count() or 2) - 2))) as pool:
        for f, r in pool.map(run, jobs):
            got.setdefault(f, []).append(r)
            print(f, json.dumps(r[0] if isinstance(r, tuple) else r), flush=True)
    if len(sys.argv) > 1:
        return
    e = [r for r in got["errors"] if r["size"] == 1 and not r["lost"]]
    out = dict(agreement=dict(torque=got["agree_torque"][0], top_speed=got["agree_speed"]),
               steps={k: got["step_" + k][0][0] for k in ("torque", "speed", "position")}, load_changes={k: got["load_" + k][0][0] for k in ("speed", "position")},
               sensor_errors=dict(motors=len(e), all_ran=all(r["ok"] for r in e), worst={k: max(r[k] for r in e) for k in ("torque_error_pct", "speed_error_rpm", "speed_ripple_rpm", "position_error_deg")},
                                  larger=[r for r in got["errors"] if r["size"] > 1], lost_messages_5pct=[r for r in got["errors"] if r["lost"]][0]), lifting=got["lift"])
    (OUT / "closed_loop.json").write_text(json.dumps(out, indent=1) + "\n", encoding="utf8", newline="\n")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.family": ["Segoe UI", "DejaVu Sans"], "font.size": 10, "axes.spines.top": False, "axes.spines.right": False, "axes.edgecolor": "#b9b2a8", "xtick.color": "#5c5750", "ytick.color": "#5c5750", "axes.labelcolor": "#5c5750"})
    f, ax = plt.subplots(2, 3, figsize=(12, 6.2), facecolor="white")
    for a, (name, title, unit) in zip(ax.flat, (("step_torque", "Torque step", "Nm"), ("step_speed", "Speed step", "rpm"), ("step_position", "Quarter turn", "degrees"),
                                                 ("load_speed", "0.3 Nm load at 1910 rpm, on and off", "rpm"), ("load_position", "0.3 Nm load while holding position", "degrees"))):
        c = got[name][0][1]
        a.axhline(c["target"], color="#8f887e", lw=1, ls=(0, (4, 3)))
        a.plot(c["t"], c["y"], color="#b06834", lw=1.6)
        a.set_title(title, loc="left", fontsize=11, color="#2b2926")
        a.set_xlabel("ms")
        a.set_ylabel(unit)
        a.grid(axis="y", color="#ece7e0", lw=.8)
        a.set_axisbelow(True)
    lo = ax.flat[3].get_ylim()
    ax.flat[3].set_ylim(min(lo[0], 1500), max(lo[1], 2200))
    a = ax.flat[5]
    a.bar([str(r["seed"]) for r in e], [r["position_error_deg"] for r in e], color="#b06834", width=.6)
    a.set_title("Position error, 8 motors with random errors", loc="left", fontsize=11, color="#2b2926")
    a.set_xlabel("motor")
    a.set_ylabel("degrees, worst of 4 places")
    f.tight_layout()
    f.savefig(OUT / "closed_loop.png", dpi=110)


if __name__ == "__main__":
    main()
