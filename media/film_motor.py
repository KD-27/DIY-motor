"""Films the 3D motor: title, specification, exploded view, assembly, cutaway and swapping the board.

    python media/film_motor.py            all scenes, into media/footage/
    python media/film_motor.py --test     one still per scene, into media/footage/test/

Run cad/motor.py and cad/board_fit.py first. Needs pyvista, pillow and ffmpeg.
"""
import json
import math
import multiprocessing as mp
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "media/footage"
W, H, FPS = 1920, 1080, 30
BG, INK, GREY, COPPER = "#f4f0ea", "#222222", "#8a857c", "#b06834"

# How far each part moves along the shaft in the exploded view (mm)
EXPLODE = dict(Cover_screws=-122, Cover=-108, Board_screws=-98, Board=-85, Encoder_chip=-85, Encoder_magnet=-60,
               Encoder_magnet_holder=-52, Clip=-44, Bearing_back=-36, Spring_washer=-27, Base=0, Core=42,
               Insulation=42, Coils=42, Bearing_front=66, Magnets_N=92, Magnets_S=92, Rotor_ring=118, Bell=140,
               Shaft=205, Thermal_pads=-106, Supply_wire_ends=-104, Wire_screws=-98)
BOARD = dict(pcb="#1f5c3a", chips="#232427", tan="#a8835f", cans="#b9bbbd", white="#e9e4da", metal="#c9cbcd")     # its parts, by colour
LABELS = [  # part, name, note, above the motor?
    ("Cover", "Cover", "also the mounting face", False),
    ("Board", "Driver board", "encoder chip in the middle", True),
    ("Encoder_magnet", "Encoder magnet", "turns with the shaft", False),
    ("Bearing_back", "Bearings", "two, 6 mm bore", True),
    ("Base", "Base", "holds everything still", False),
    ("Coils", "Core and coils", "12 teeth, 15 turns each", True),
    ("Magnets_N", "Magnets", "14, glued inside the ring", False),
    ("Rotor_ring", "Steel ring", "carries the magnetic field", True),
    ("Bell", "Bell", "joins the ring to the shaft", False),
    ("Shaft", "Shaft", "6 mm", True)]
SPECS = [("60 mm", "outside diameter"), ("0.33 Nm", "continuous torque, no heatsink, simulated"),
         ("0.52 Nm", "when mounted on metal, simulated"), ("24 V", "about 2900 rpm with no load"),
         ("440 g", "weight, calculated without the electronics"), ("Built-in encoder", "always knows the shaft angle"),
         ("Closed loop", "torque, speed and position")]


def font(size, bold=False):
    return ImageFont.truetype(f"C:/Windows/Fonts/{'segoeuib' if bold else 'segoeui'}.ttf", size)


def ease(x):
    x = min(1, max(0, x))
    return x * x * (3 - 2 * x)


class Studio:
    def __init__(self, cut=False):
        import pyvista as pv
        self.pl = pv.Plotter(off_screen=True, window_size=(W, H), lighting="none")
        self.pl.set_background(BG)
        self.actors = {}
        folder = ROOT / "cad/out" / ("cut" if cut else "")
        real = [k for k in BOARD if (folder / f"Board-{k}.stl").exists() and pv.read(folder / f"Board-{k}.stl").n_cells]     # made by cad/board_fit.py
        for k in real:
            m = pv.read(folder / f"Board-{k}.stl").clean(lines_to_points=False, polys_to_lines=False, strips_to_polys=False).compute_normals(feature_angle=35, split_vertices=True, consistent_normals=False)
            self.actors["Board" if k == "pcb" else "Board-" + k] = (self.pl.add_mesh(
                m, color=BOARD[k], smooth_shading=True, ambient=0.22, diffuse=0.8, specular=0.2, specular_power=22), False)
        for p in json.loads((ROOT / "cad/parts.json").read_text()):
            if real and p["name"] in ("Board", "Encoder_chip"):
                continue
            f = ROOT / "cad/out" / ("cut" if cut else "") / f"{p['name']}.stl"
            if not f.exists():
                continue
            m = pv.read(f).clean()
            if p["name"] == "Coils" and not cut:
                m = pv.merge([m.rotate_z(30 * k) for k in range(12)])
            m = m.compute_normals(feature_angle=35, split_vertices=True, consistent_normals=False)
            shine = p["material"] in ("alu", "steel", "stainless", "brass", "copper", "magnet")
            self.actors[p["name"]] = (self.pl.add_mesh(
                m, color=p["color"], smooth_shading=True, ambient=0.22, diffuse=0.8,
                specular=0.35 if shine else 0.08, specular_power=22), p["turns"])
        for pos, power in (((250, -200, 330), 0.85), ((-300, -260, 60), 0.5), ((40, 330, 120), 0.35),
                           ((0, -120, -300), 0.22)):
            self.pl.add_light(pv.Light(position=pos, focal_point=(0, 0, 10), intensity=power, light_type="scene light"))
        self.pl.enable_anti_aliasing("ssaa")

    def shot(self, az, el, dist, look=(0, 0, 10), up=(0, 0, 1), spin=0.0, explode=None, shift=(0, 0)):
        """Camera angles in degrees; shift moves the picture, as a share of its height."""
        a, e = math.radians(az), math.radians(el)
        d = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
        cam = self.pl.camera
        cam.focal_point, cam.position, cam.up = look, tuple(np.array(look) + d * dist), up
        cam.view_angle = 24
        cam.SetWindowCenter(-2 * shift[0] * H / W, -2 * shift[1])
        for n, (act, turns) in self.actors.items():
            act.SetPosition(0, 0, (explode or {}).get(n.split("-")[0], 0))
            act.SetOrientation(0, 0, spin if turns else 0)
        self.pl.reset_camera_clipping_range()
        self.pl.render()
        return Image.fromarray(self.pl.screenshot(None, return_img=True)[..., :3])

    def where(self, p):
        r = self.pl.renderer
        r.SetWorldPoint(*p, 1)
        r.WorldToDisplay()
        x, y, _ = r.GetDisplayPoint()
        k = self.pl.render_window.GetSize()
        return x * W / k[0], H - y * H / k[1]


def blend(a):
    """Ink colour faded towards the background."""
    def f(col):
        c, b = (np.array([int(h[i:i + 2], 16) for i in (1, 3, 5)]) for h in (col, BG))
        return tuple(int(v) for v in b + (c - b) * a)
    return f


def heading(d, title, sub="", a=1.0):
    f = blend(a)
    d.text((90, 62), title, font=font(54, True), fill=f(INK))
    if sub:
        d.text((92, 134), sub, font=font(27), fill=f(GREY))


def tag(d, name, note, at, box, a, right=False):
    """A label with a line to the point it names."""
    f = blend(a)
    x, y = box
    wide = max(d.textlength(name, font(27, True)), d.textlength(note, font(20)))
    end = (x - 14 if not right else x + wide + 14, y + 20)
    d.line([end, at], fill=f(COPPER), width=2)
    d.ellipse([at[0] - 5, at[1] - 5, at[0] + 5, at[1] + 5], fill=f(COPPER))
    d.text((x, y), name, font=font(27, True), fill=f(INK))
    d.text((x, y + 36), note, font=font(20), fill=f(GREY))


# ---- Scenes: each draws the frame at time t (0 to 1) ----
def title(st, t):
    im = st.shot(-62 + 50 * t, 24, 305, look=(0, 0, 12), spin=300 * t, shift=(0, -0.13))
    d, f = ImageDraw.Draw(im), blend(ease(t * 5))
    d.text((W / 2, 130), "DIY Motor", font=font(92, True), fill=f(INK), anchor="mm")
    d.text((W / 2, 212), "A closed-loop brushless motor, designed from scratch", font=font(32), fill=f(GREY), anchor="mm")
    return im


def specs(st, t):
    im = st.shot(-12 + 60 * t, 22, 245, look=(0, 0, 14), spin=300 + 540 * t, shift=(0.36, 0))
    d = ImageDraw.Draw(im)
    heading(d, "We started with a specification")
    for i, (big, small) in enumerate(SPECS):
        a = ease((t - 0.05 - i * 0.095) / 0.06)
        if a > 0:
            f = blend(a)
            d.text((92, 172 + i * 122), big, font=font(42, True), fill=f(COPPER))
            d.text((94, 228 + i * 122), small, font=font(25), fill=f(GREY))
    return im


def side(st, k, spin, sway):
    ex = {n: v * k for n, v in EXPLODE.items()}
    return st.shot(-90, -24 + sway, 300 + 282 * k, look=(0, 0, 11 + 47 * k), up=(1, 0, 0), spin=spin, explode=ex), ex


def exploded(st, t):
    k = ease(t / 0.38)
    im, ex = side(st, k, 90 * t, 4 * t)
    d = ImageDraw.Draw(im)
    heading(d, "Every part, designed in FreeCAD", "Checked for fit: nothing overlaps")
    for i, (part, name, note, above) in enumerate(LABELS):
        a = ease((t - 0.40 - i * 0.022) / 0.06)
        if a > 0:
            c = st.actors[part][0].GetBounds()
            r = (c[1] - c[0]) / 2 * 0.8
            x, y = st.where((r if above else -r, 0, (c[4] + c[5]) / 2))
            by = 262 if above else 800
            wide = max(d.textlength(name, font(27, True)), d.textlength(note, font(20)))
            bx = min(max(60, x - wide / 2), W - wide - 60)
            f = blend(a)
            d.line([(x, by + 72 if above else by - 8), (x, y)], fill=f(COPPER), width=2)
            d.ellipse([x - 5, y - 5, x + 5, y + 5], fill=f(COPPER))
            d.text((bx + wide / 2, by), name, font=font(27, True), fill=f(INK), anchor="ma")
            d.text((bx + wide / 2, by + 36), note, font=font(20), fill=f(GREY), anchor="ma")
    return im


def assembly(st, t):
    k = 1 - ease(t / 0.72)
    im, _ = side(st, k, 90 + 400 * max(0, t - 0.6) ** 2 * 4, 4)
    heading(ImageDraw.Draw(im), "Putting it together")
    return im


CUT = [("Air gap", "0.7 mm between core and magnets", (24.65, 0, 19.0), (1450, 420)),
       ("Coils", "0.87 mm copper wire", (20.5, 0, 26.6), (1450, 255)),
       ("Bearing", "holds the shaft true", (0, -5.0, 25.0), (210, 330)),
       ("Encoder magnet", "1 mm from the chip that reads it", (0, -2.0, -4.4), (130, 700)),
       ("Driver board", "reads the encoder, drives the coils", (17.0, 0, -8.5), (1450, 760))]


def cutaway(st, t):
    im = st.shot(-52 + 14 * t, 14, 235, look=(0, 0, 14), shift=(0, -0.04))
    d = ImageDraw.Draw(im)
    heading(d, "Inside the motor", "Cut open to show how it fits")
    for i, (name, note, p, box) in enumerate(CUT):
        a = ease((t - 0.10 - i * 0.09) / 0.07)
        if a > 0:
            tag(d, name, note, st.where(p), box, a, right=box[0] < W / 2)
    return im


SWAP = [(.10, "1. Take off the cover", "four screws"), (.32, "2. Undo nine small screws", "they also hold the five power wires"),
        (.54, "3. Slide the board out", "unplug two small plugs"), (.76, "4. Fit a new one", "it finds the encoder's zero by itself")]


def swap(st, t):
    """A burnt board comes off without soldering."""
    k = [ease((t - a) / .16) for a, *_ in SWAP]
    back = 1 - k[3]
    ex = dict(Cover_screws=-118 * k[0], Cover=-92 * k[0], Thermal_pads=-92 * k[0], Board_screws=-85 * k[1] * back, Wire_screws=-85 * k[1] * back,
              Supply_wire_ends=-68 * k[1] * back, Board=-46 * k[2] * back)
    im = st.shot(-90 - 14 * t, -34, 420, look=(0, 0, -28), up=(1, 0, 0), explode=ex, shift=(.13, 0))
    d = ImageDraw.Draw(im)
    heading(d, "Easy to repair", "A burnt board swaps without soldering")
    for i, (a, big, small) in enumerate(SWAP):
        f = blend(ease((t - a) / .06))
        if t > a:
            d.text((92, 300 + i * 130), big, font=font(36, True), fill=f(COPPER))
            d.text((94, 350 + i * 130), small, font=font(25), fill=f(GREY))
    return im


SCENES = dict(title=(title, 5), specs=(specs, 10), exploded=(exploded, 9), assembly=(assembly, 6), cutaway=(cutaway, 8),
              swap=(swap, 8))


def ffmpeg():
    return shutil.which("ffmpeg") or "C:/ffmpeg/ffmpeg-8.1.1-full_build/bin/ffmpeg.exe"


def write(name, frames):
    """Save the frames as a clip."""
    p = subprocess.Popen([ffmpeg(), "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(FPS),
                          "-i", "-", "-c:v", "libx264", "-crf", "16", "-pix_fmt", "yuv420p", str(OUT / f"{name}.mp4")],
                         stdin=subprocess.PIPE)
    for im in frames:
        p.stdin.write(im.tobytes())
    p.stdin.close()
    if p.wait():
        raise RuntimeError(f"ffmpeg failed on {name}")


def film(job):
    name, test = job
    draw, secs = SCENES[name]
    st = Studio(cut=name == "cutaway")
    if test:
        (OUT / "test").mkdir(parents=True, exist_ok=True)
        draw(st, 0.9 if name != "assembly" else 0.35).save(OUT / f"test/{name}.png")
        return name
    n = secs * FPS
    write(name, (draw(st, i / (n - 1)) for i in range(n)))
    return name


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    picked = [a for a in sys.argv[1:] if a in SCENES] or list(SCENES)
    with mp.Pool(min(len(picked), 5)) as pool:
        for done in pool.imap_unordered(film, [(s, "--test" in sys.argv) for s in picked]):
            print("done:", done, flush=True)
