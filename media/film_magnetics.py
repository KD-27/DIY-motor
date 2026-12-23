"""Films the magnetic field while the rotor turns under load, from real FEMM solutions.

    python media/film_magnetics.py      makes media/footage/magnetics.mp4 and media/magnetics.png

Needs FEMM and ffmpeg. Run sim/motor_fem.py first.
"""
import json
import math
import multiprocessing as mp
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "sim"))
from motor_fem import P, PP, R_OUT, build, winding  # noqa: E402

FRAMES, LOOPS, AMPS = 48, 5, 5.0          # one electrical cycle, repeated
BG, INK, GREY, COPPER = "#f4f0ea", "#222222", "#8a857c", "#b06834"
SPAN = 360 / PP
PHASE = {"A": "#7a4b8c", "B": "#3b6a8f", "C": "#4f7d52"}


def read_ans(path):
    lines = Path(path).read_text().splitlines()
    i = next(k for k, s in enumerate(lines) if s.strip().lower() == "[solution]") + 1
    n = int(lines[i])
    nodes = np.array([s.split()[:3] for s in lines[i + 1:i + 1 + n]], float)
    i += n + 1
    m = int(lines[i])
    return nodes, np.array([s.split()[:3] for s in lines[i + 1:i + 1 + m]], int)


def frame(job):
    k, model, phi, torque = job
    import femm
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import LinearSegmentedColormap
    from matplotlib.tri import Triangulation
    plt.rcParams["font.family"] = "Segoe UI"

    ang = k * SPAN / FRAMES
    th = np.radians(PP * np.arange(0, 361) * SPAN / 360)
    wave = -AMPS * np.sin(th[:, None] + phi)
    cur = -AMPS * np.sin(math.radians(PP * ang) + phi)
    mine = model.with_name(f"f{k}.fem")
    femm.openfemm(1)
    femm.opendocument(str(model))
    femm.mi_saveas(str(mine))
    femm.mi_modifyboundprop("age", 11, ang)
    for c, i in zip("ABC", cur):
        femm.mi_modifycircprop(c, 1, float(i))
    femm.mi_analyze(1)
    femm.closefemm()

    nodes, tri = read_ans(mine.with_suffix(".ans"))
    x, y, A = nodes.T
    r = np.hypot(x, y)
    p = nodes[tri]
    area2 = ((p[:, 1, 0] - p[:, 0, 0]) * (p[:, 2, 1] - p[:, 0, 1])
             - (p[:, 2, 0] - p[:, 0, 0]) * (p[:, 1, 1] - p[:, 0, 1])) * 1e-3
    gx = sum(p[:, i, 2] * (p[:, (i + 1) % 3, 1] - p[:, (i + 2) % 3, 1]) for i in range(3)) / area2
    gy = sum(p[:, i, 2] * (p[:, (i + 2) % 3, 0] - p[:, (i + 1) % 3, 0]) for i in range(3)) / area2
    B = np.hypot(gx, gy)
    tri, B = tri[r[tri].max(1) < P["r_rotor"] + 0.01], B[r[tri].max(1) < P["r_rotor"] + 0.01]
    outer = r[tri].min(1) > R_OUT - 0.02                      # the rotor's own mesh, turned into place
    c, s = math.cos(math.radians(ang)), math.sin(math.radians(ang))
    turn = r > R_OUT - 0.02
    X, Y = np.where(turn, c * x - s * y, x), np.where(turn, s * x + c * y, y)

    cmap = LinearSegmentedColormap.from_list("copper", [BG, "#ecd3b8", "#d08a4e", COPPER, "#5a2c10", "#2a1206"])
    fig = plt.figure(figsize=(19.2, 10.8), dpi=100, facecolor=BG)
    ax = fig.add_axes([0.0, 0.02, 0.60, 0.96])
    lev = np.linspace(-abs(A).max(), abs(A).max(), 28)       # even count, so no line at zero
    for sel in (~outer, outer):
        t = Triangulation(X, Y, tri[sel])
        im = ax.tripcolor(t, facecolors=B[sel], cmap=cmap, vmin=0, vmax=2, rasterized=True)
        ax.tricontour(t, A, levels=lev, colors=INK, linewidths=0.8, linestyles="solid", alpha=0.55)
    circle = np.radians(np.arange(361))
    for rad in (P["r_bore"], P["r_rotor"]):
        ax.plot(rad * np.cos(circle), rad * np.sin(circle), color=INK, lw=1.2)
    edge = lambda R, d: (R * math.cos(d), R * math.sin(d))
    pole = 360 / P["poles"]
    h = pole * P["pole_arc"] / 2
    for m in range(P["poles"]):
        a = np.radians(m * pole + ang + np.linspace(-h, h, 12))
        px = np.r_[P["r_mag_in"] * np.cos(a), P["r_mag_out"] * np.cos(a[::-1])]
        py = np.r_[P["r_mag_in"] * np.sin(a), P["r_mag_out"] * np.sin(a[::-1])]
        ax.fill(px, py, fill=False, ec=INK, lw=1.0)
        ax.text(*edge(26.25, math.radians(m * pole + ang)), "SN"[m % 2], ha="center", va="center",
                fontsize=11, weight="bold", color=INK)
    half = lambda R, w: math.asin(w / 2 / R)
    rs, r1 = P["r_stator"], P["r_stator"] - P["tip_h"]
    r2, r3 = r1 - P["tip_slope"], P["r_slot"]
    r_top = r1 * math.cos(half(r1, P["slot_open"]))
    for m, (ph, _) in enumerate(winding()):                   # coils, brighter with more current
        for sd in (-1, 1):
            t0, e = math.radians(m * 30), sd * math.radians(14.2)
            cx = [edge(r3 + 0.25, t0 + sd * half(r3, P["tooth_w"] + 0.5)), edge(r3 + 0.25, t0 + e),
                  edge(r_top - 0.3, t0 + e), edge(r2 - 0.1, t0 + sd * half(r2, P["tooth_w"] + 0.5))]
            ax.fill(*zip(*cx), color=PHASE[ph], lw=0, alpha=0.12 + 0.6 * abs(cur["ABC".index(ph)]) / AMPS)
    for m in range(P["slots"]):
        cc = math.radians((m + 0.5) * 30)
        g = math.radians(15)
        o = lambda R: half(R, P["slot_open"])
        b = g - half(r3, P["tooth_w"])
        pts = [edge(rs, cc - o(rs)), edge(r1, cc - o(r1)), edge(r2, cc - g + half(r2, P["tooth_w"]))]
        pts += [edge(r3, cc + u) for u in np.linspace(-b, b, 9)]
        pts += [edge(r2, cc + g - half(r2, P["tooth_w"])), edge(r1, cc + o(r1)), edge(rs, cc + o(rs))]
        ax.plot(*zip(*pts), color=INK, lw=1.2)
        a = np.linspace(m * math.radians(30) - g + o(rs), m * math.radians(30) + g - o(rs), 20)
        ax.plot(rs * np.cos(a), rs * np.sin(a), color=INK, lw=1.2)
    ax.set(xlim=(-31.5, 31.5), ylim=(-31.5, 31.5), aspect="equal")
    ax.axis("off")

    T = lambda x, y, s, **k: fig.text(x, y, s, **{"color": INK, "va": "top", **k})
    T(0.625, 0.93, "The magnetic field", fontsize=38, weight="bold")
    T(0.625, 0.862, "Simulated in FEMM, running at 5 A", fontsize=19, color=GREY)
    for i, (big, small) in enumerate((
            (f"{torque[0]:.2f} Nm", "turning force at 5 A"),
            (f"{torque[1]:.2f} Nm", "turning force at 8 A"),
            ("14 magnets, 12 coils", "a layout that turns smoothly"))):
        T(0.625, 0.775 - i * 0.105, big, fontsize=27, weight="bold", color=COPPER)
        T(0.625, 0.722 - i * 0.105, small, fontsize=16, color=GREY)
    a2 = fig.add_axes([0.625, 0.205, 0.33, 0.19], facecolor=BG)
    for j, (col, name) in enumerate((v, k) for k, v in PHASE.items()):
        a2.plot(np.arange(361) * SPAN / 360, wave[:, j], color=col, lw=2.5)
        a2.plot([ang], [cur[j]], "o", color=col, ms=12, label=f"Coil group {name}")
    a2.axvline(ang, color=GREY, lw=1, zorder=0)
    a2.set(xlim=(0, SPAN), ylim=(-6, 6), xticks=[], yticks=[-5, 0, 5])
    a2.set_yticklabels(["-5 A", "0", "5 A"], fontsize=14, color=GREY)
    a2.spines[:].set_visible(False)
    a2.tick_params(length=0)
    a2.legend(loc="lower left", bbox_to_anchor=(-0.02, 1.0), ncol=3, frameon=False, fontsize=15,
              handletextpad=0.1, columnspacing=1.2)
    cax = fig.add_axes([0.625, 0.115, 0.33, 0.018])
    cb = fig.colorbar(im, cax=cax, orientation="horizontal", ticks=[0, 1, 2])
    cb.ax.set_xticklabels(["0 T", "1 T", "2 T"], fontsize=14, color=GREY)
    cb.outline.set_visible(False)
    cb.ax.tick_params(length=0)
    T(0.625, 0.17, "Field strength", fontsize=16, color=GREY)
    fig.savefig(model.with_name(f"frame_{k:03d}.png"), facecolor=BG)
    plt.close(fig)


def main():
    import femm
    mag = json.loads((ROOT / "sim/results/magnetics.json").read_text())
    curve = {c["amps_peak"]: c["torque_Nm"] for c in mag["torque_curve"]}
    tmp = Path(tempfile.mkdtemp(prefix="film_"))
    model = tmp / "motor.fem"
    femm.openfemm(1)
    build(model)
    femm.closefemm()
    jobs = [(k, model, np.radians(mag["phase_angles_deg"]), (curve[5], curve[8])) for k in range(FRAMES)]
    if "--test" in sys.argv:
        jobs = jobs[7:8]
    with mp.Pool(min(6, max(1, mp.cpu_count() - 2))) as pool:
        pool.map(frame, jobs, 1)
    shutil.copy(tmp / "frame_007.png", ROOT / "media/magnetics.png")
    if "--test" in sys.argv:
        return
    ff = shutil.which("ffmpeg") or "C:/ffmpeg/ffmpeg-8.1.1-full_build/bin/ffmpeg.exe"
    (ROOT / "media/footage").mkdir(exist_ok=True)
    subprocess.run([ff, "-v", "error", "-y", "-stream_loop", str(LOOPS - 1), "-framerate", "30",
                    "-i", str(tmp / "frame_%03d.png"), "-c:v", "libx264", "-crf", "16", "-pix_fmt", "yuv420p",
                    str(ROOT / "media/footage/magnetics.mp4")], check=True)
    shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    main()
