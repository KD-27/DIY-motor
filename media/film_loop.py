"""Films the design review, the closed-loop tests, the results and the end card, from simulation data.

    python media/film_loop.py            all scenes, into media/footage/
    python media/film_loop.py --test     one still per scene, into media/footage/test/

Run cad/motor.py, cad/board_fit.py, pcb/driver/heat.py and sim/closed_loop.py first.
"""
import json
import math
import multiprocessing as mp
import sys

import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parent.parent / "sim"))
import film_motor as fm  # noqa: E402
from film_motor import BG, COPPER, GREY, H, INK, OUT, ROOT, W, Studio, blend, ease, font, heading  # noqa: E402

GREEN, LINE = "#2f7d5b", "#d9d2c8"
RPM = 30 / math.pi


# ---- Simulation runs shown in the film ----
def run_speed():
    from motor_sim import ready
    m = ready()
    m.speed(0)
    m.run(.02)
    n = len(m.log)
    marks = []
    for secs, speed, load in ((.02, 0, 0), (.12, 210, 0), (.08, 210, -.3), (.08, 210, 0), (.2, 100, 0)):
        m.speed(speed)
        m.load = load
        m.run(secs)
        marks += [(speed, load)] * round(secs * 2000)
    d = m.data()
    return dict(t=d["t"][n:] - d["t"][n], angle=(d["angle"] - m.mount)[n:], y=d["speed"][n:] * RPM, goal=np.array([a * RPM for a, _ in marks]), load=np.array([b for _, b in marks]), torque=d["torque"][n:])


def run_lift():
    from motor_sim import ready
    m = ready(arm=(.1, .2))
    zero = m.mount                                             # control angle when the arm points to the right
    m.position(zero - math.pi / 2 + 2 * math.pi * round((m.s.position - zero) / 2 / math.pi))
    m.run(.8)
    base = m.s.position_ref + math.pi / 2
    n = len(m.log)
    goals, push = [], []
    for secs, deg, load in ((.15, -90, 0), (.45, 0, 0), (.4, 90, 0), (.06, 90, -.4), (.35, 90, 0), (.5, 180, 0)):
        m.position(base + math.radians(deg))
        m.load = load
        m.run(secs)
        goals += [deg] * round(secs * 2000)
        push += [load] * round(secs * 2000)
    d = m.data()
    a = (d["angle"] - base)[n:]
    return dict(t=d["t"][n:] - d["t"][n], angle=a, y=np.degrees(a), goal=np.array(goals, float), load=np.array(push), torque=d["torque"][n:])


def sample(r, secs, slower):
    """Which simulation sample to show after this much film."""
    return min(len(r["t"]) - 1, int(max(0, secs - .5) / slower * 2000))


def chart(d, box, r, i, lo, hi, ticks, unit, name):
    """A live chart: target and what the motor did, up to sample i."""
    x0, y0, x1, y1 = box
    X = lambda k: x0 + (x1 - x0) * r["t"][k] / r["t"][-1]
    Y = lambda v: y1 - (y1 - y0) * (v - lo) / (hi - lo)
    d.text((x0, y0 - 52), name, font=font(27, True), fill=INK)
    d.text((x1, y0 - 46), "- - target", font=font(22), fill=GREY, anchor="ra")
    d.text((x1 - 130, y0 - 46), "motor", font=font(22, True), fill=COPPER, anchor="ra")
    for v in ticks:
        d.line([(x0, Y(v)), (x1, Y(v))], fill=LINE, width=2)
        d.text((x0 - 14, Y(v)), f"{v}", font=font(20), fill=GREY, anchor="rm")
    d.text((x0 - 14, y1 + 26), unit, font=font(20), fill=GREY, anchor="rm")
    d.text((x1, y1 + 26), f"{r['t'][-1]:.2f} s".replace(".00", ""), font=font(20), fill=GREY, anchor="rm")
    ks = range(0, len(r["t"]), 6)
    goal = [(X(k), Y(r["goal"][k])) for k in ks]
    for k in range(0, len(goal) - 1, 4):
        d.line(goal[k:k + 3], fill=GREY, width=2)
    pts = [(X(k), Y(r["y"][k])) for k in range(0, i + 1, 3)]
    if len(pts) > 1:
        d.line(pts, fill=COPPER, width=5, joint="curve")
    d.ellipse([X(i) - 8, Y(r["y"][i]) - 8, X(i) + 8, Y(r["y"][i]) + 8], fill=COPPER)


def pill(d, text, at, colour):
    wide = d.textlength(text, font(28, True))
    d.rounded_rectangle([at[0], at[1], at[0] + wide + 44, at[1] + 56], 10, fill=colour)
    d.text((at[0] + 22, at[1] + 27), text, font=font(28, True), fill="white", anchor="lm")


# ---- Scenes: each draws the frame at time t (0 to 1) ----
def review(st, t):
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    heading(d, "The design review found real problems", "Heat on the driver board at 8 A, simulated")
    heat = json.loads((ROOT / "pcb/driver/heat.json").read_text())["cases"]["8 A at 2000 rpm, on a metal plate"]
    pic = Image.open(ROOT / "pcb/driver/heat.png").convert("RGB")
    k = 1.02
    for j, (x, start, label, key) in enumerate(((20, .03, "Before", "without_pads_C"), (656, .34, "After: thermal pads to the cover", "with_pads_C"))):
        a = ease((t - start) / .08)
        if a <= 0:
            continue
        p = pic.crop((x, 76, x + 608, 682)).resize((round(608 * k), round(606 * k)), Image.LANCZOS)
        px = 110 + j * 680
        im.paste(Image.blend(Image.new("RGB", p.size, BG), p, a), (px, 215))
        f = blend(a)
        d.text((px + 310, 868), f"{heat[key]['transistors']:.0f} °C", font=font(58, True), fill=f(COPPER), anchor="mm")
        d.text((px + 310, 922), label, font=font(26), fill=f(GREY), anchor="mm")
    for j, (big, small) in enumerate((("Also fixed", ""), ("Current readings", "one phase read 15% high, now under 1.4%"), ("Parts for 125 °C", "five were only rated to 85 °C"))):
        a = ease((t - .52 - j * .09) / .07)
        f = blend(a)
        if a > 0:
            d.text((1480, (330 if j else 390) + j * 130), big, font=font(34, True), fill=f(COPPER if j else INK))
            words, line, y = small.split(), "", 378 + j * 130
            for w in words + [None]:
                if w is None or d.textlength(line + " " + w, font(23)) > 380:
                    d.text((1482, y), line, font=font(23), fill=f(GREY))
                    line, y = w or "", y + 30
                else:
                    line = (line + " " + w).strip()
    return im


def speed(st, t):
    r = st.run
    i = sample(r, t * 11, 20)
    im = st.shot(-60, 26, 270, look=(0, 0, 12), spin=math.degrees(r["angle"][i]), shift=(-.42, -.05))
    d = ImageDraw.Draw(im)
    heading(d, "Closed loop: holding speed", "The board's own control code runs the simulated motor. Shown 20 times slower.")
    chart(d, (980, 330, 1810, 830), r, i, 0, 2400, (0, 500, 1000, 1500, 2000), "rpm", "Speed")
    d.text((980, 900), f"{int(round(r['y'][i]))} rpm", font=font(52, True), fill=COPPER)
    if r["load"][i]:
        pill(d, "0.3 Nm load", (1300, 908), GREEN)
    return im


def arm(st):
    """Add the arm and its 200 g weight to the shaft."""
    import pyvista as pv
    z = 47
    bar = pv.Box((-9, 100, -5, 5, z - 3, z + 3))
    hub = pv.Cylinder(center=(0, 0, z), direction=(0, 0, 1), radius=11, height=9, resolution=60)
    weight = pv.Cylinder(center=(100, 0, z), direction=(0, 0, 1), radius=16, height=25, resolution=80)
    for name, m, c in (("Arm", bar, COPPER), ("Hub", hub, COPPER), ("Weight", weight, "#33363b")):
        m = m.triangulate().compute_normals(feature_angle=35, split_vertices=True, consistent_normals=False)
        st.actors[name] = (st.pl.add_mesh(m, color=c, smooth_shading=True, ambient=.22, diffuse=.8, specular=.25, specular_power=22), True)


def lift(st, t):
    r = st.run
    i = sample(r, t * 11, 5)
    im = st.shot(-68, 62, 760, look=(0, 0, 20), up=(0, 1, 0), spin=math.degrees(r["angle"][i]), shift=(-.42, -.1))
    d = ImageDraw.Draw(im)
    heading(d, "Closed loop: holding position", "Lifting 200 g on a 100 mm arm. Shown 5 times slower.")
    chart(d, (980, 330, 1810, 830), r, i, -110, 200, (-90, 0, 90, 180), "degrees", "Arm angle")
    d.text((980, 900), f"{int(round(r['y'][i]))}°", font=font(52, True), fill=COPPER)
    if r["load"][max(0, i - 90):i + 1].any():
        pill(d, "Pushed by 0.4 Nm", (1180, 908), GREEN)
    return im


def facts():
    c = json.loads((ROOT / "sim/results/closed_loop.json").read_text())
    e = c["sensor_errors"]
    assert e["all_ran"]
    return [(f"{c['steps']['torque']['reached_ms']} ms", "for torque to follow a command"), (f"{c['steps']['speed']['settled_ms']} ms", f"from standstill to {c['steps']['speed']['target_rpm']} rpm"),
            (f"{e['worst']['position_error_deg']}°", f"largest position error of {e['motors']} motors, sensor errors included"), ("Within 1%", "torque agrees with the magnetic design"),
            ("30 of 30", "firmware tests passed"), ("Repairable", "the board swaps without soldering")]


def results(st, t):
    im = st.shot(-12 + 60 * t, 22, 245, look=(0, 0, 14), spin=700 * t, shift=(.36, 0))
    d = ImageDraw.Draw(im)
    heading(d, "What the simulation shows")
    for i, (big, small) in enumerate(facts()):
        a = ease((t - .04 - i * .08) / .06)
        if a > 0:
            f = blend(a)
            d.text((92, 190 + i * 136), big, font=font(46, True), fill=f(COPPER))
            d.text((94, 252 + i * 136), small, font=font(26), fill=f(GREY))
    return im


def end(st, t):
    im = st.shot(-62 + 30 * t, 24, 370, look=(0, 0, 12), spin=200 * t, shift=(0, -.13))
    d, f = ImageDraw.Draw(im), blend(ease(t * 5))
    d.text((W / 2, 130), "DIY Motor", font=font(92, True), fill=f(INK), anchor="mm")
    d.text((W / 2, 212), "Designed and tested in simulation. Nothing has been built.", font=font(32), fill=f(GREY), anchor="mm")
    d.text((W / 2, 1010), "Made with FEMM, FreeCAD, KiCad and MuJoCo", font=font(26), fill=f(GREY), anchor="mm")
    return im


SCENES = dict(review=(review, 9), speed=(speed, 11), lift=(lift, 11), results=(results, 9), end=(end, 4))
STILL = dict(speed=.45, lift=.68)


def film(job):
    name, test = job
    draw, secs = SCENES[name]
    st = None if name == "review" else Studio()
    if name in ("speed", "lift"):
        st.run = run_speed() if name == "speed" else run_lift()
        if name == "lift":
            arm(st)
        print(name, "from the simulation: %.2f s, %.0f to %.0f, ends %.2f off its target" % (st.run["t"][-1], st.run["y"].min(), st.run["y"].max(), st.run["y"][-1] - st.run["goal"][-1]), flush=True)
    if test:
        (OUT / "test").mkdir(parents=True, exist_ok=True)
        draw(st, STILL.get(name, .95)).save(OUT / f"test/{name}.png")
        return name
    fm.write(name, (draw(st, i / (secs * fm.FPS - 1)) for i in range(secs * fm.FPS)))
    return name


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    picked = [a for a in sys.argv[1:] if a in SCENES] or list(SCENES)
    with mp.Pool(min(len(picked), 5)) as pool:
        for done in pool.imap_unordered(film, [(s, "--test" in sys.argv) for s in picked]):
            print("done:", done, flush=True)
