"""Films the driver board: schematic, copper layers and the finished board turning over.

    python media/film_board.py            media/footage/board.mp4 (12 s)
    python media/film_board.py --test     one still from each part, into media/footage/test/

Run the layout first (pcb/README.md). Needs pillow, pymupdf, ffmpeg and KiCad.
"""
import io
import shutil
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import pymupdf
from PIL import Image, ImageDraw

from film_motor import BG, COPPER, FPS, GREY, H, INK, OUT, ROOT, W, blend, ease, font, heading

CLI = r"C:\Program Files\KiCad\10.0\bin\kicad-cli.exe"
BOARD = ROOT / "pcb/driver/driver.kicad_pcb"
SCH = ROOT / "pcb/driver/driver.kicad_sch"
LAYERS = [("F.Cu", "Motor side", "encoder, processor", "#b06834"), ("In1.Cu", "Ground", "one whole sheet", "#8a857c"),
          ("In2.Cu", "Signals and 3.3 V", "", "#5b7f95"), ("In3.Cu", "24 V supply", "one whole sheet", "#c0504d"),
          ("In4.Cu", "Ground", "one whole sheet", "#8a857c"), ("B.Cu", "Cover side", "transistors, driver chip", "#6b8e5a")]
PART = (3.5, 3.5, 5.0)                       # seconds: schematic, layers, turning board
TMP = Path(tempfile.gettempdir()) / "film_board"


def kicad(*a):
    subprocess.run([CLI, *map(str, a)], check=True, capture_output=True)


def pdf_picture(path, clip=None, width=3200):
    page = pymupdf.open(path)[0]
    r = clip or page.rect
    k = width / r.width
    return Image.open(io.BytesIO(page.get_pixmap(matrix=pymupdf.Matrix(k, k), clip=r).tobytes("png"))).convert("RGB")


def schematic():
    kicad("sch", "export", "pdf", "--no-background-color", "--exclude-drawing-sheet", "-o", TMP / "sch.pdf", SCH)
    im = np.asarray(pdf_picture(TMP / "sch.pdf", width=3800)).astype(float) / 255
    return Image.fromarray((im * [244, 240, 234]).astype("uint8"))


def layer(job):
    """One copper layer in its own colour, seen from the motor."""
    name, _, _, col = job
    f = TMP / (name + ".pdf")
    kicad("pcb", "export", "pdf", "--mode-single", "--black-and-white", "-l", name + ",Edge.Cuts", "-o", f, BOARD)
    page = pymupdf.open(f)[0]
    mm = 72 / 25.4
    im = pdf_picture(f, pymupdf.Rect(*(v * mm for v in (72.5, 72.5, 127.5, 127.5))) & page.rect, 760).convert("L")
    dark = 1 - np.asarray(im).astype(float) / 255
    c = [int(col[i:i + 2], 16) for i in (1, 3, 5)]
    y, x = np.mgrid[:im.height, :im.width] / im.width * 55 - 27.5
    board = (np.hypot(x, y) < 26.5).astype(float)
    for u in (-1, 1):
        for v in (-1, 1):
            board[np.hypot(x - u * 17.39, y - v * 17.39) < 3.7] = 0
    return Image.fromarray(np.dstack([np.full(dark.shape, k) for k in c] + [255 * np.maximum(dark, .14) * board]).astype("uint8"), "RGBA")


def turning(job):
    i, x, z = job
    f = TMP / f"spin{i:03d}.png"
    kicad("pcb", "render", "-w", 2400, "--height", 1620, "--side", "top", "--perspective", "--zoom", "0.92", "--quality", "basic",      # "high" takes 6 times longer
          "--background", "transparent", "--rotate", f"{x:.2f},0,{z:.2f}", "-o", f, BOARD)
    return f


def main(test=False):
    TMP.mkdir(exist_ok=True)
    OUT.mkdir(parents=True, exist_ok=True)
    n = [int(s * FPS) for s in PART]
    pick = [int(n[0] * .9), n[0] + int(n[1] * .97), n[0] + n[1] + int(n[2] * .22), n[0] + n[1] + int(n[2] * .85)] if test else range(sum(n))
    spin = {}
    for i in pick:
        t = (i - n[0] - n[1]) / (n[2] - 1)
        if t >= 0:
            spin[i] = (i, -38 + 218 * ease((t - .38) / .30), 25 * t + 168)
    with ThreadPoolExecutor(3) as ex:
        sch = ex.submit(schematic)
        copper = list(ex.map(layer, LAYERS))
        shots = dict(zip(spin, ex.map(turning, spin.values())))
        sch = sch.result()

    def frame(i):
        im = Image.new("RGB", (W, H), BG)
        d = ImageDraw.Draw(im)
        if i < n[0]:
            t = i / (n[0] - 1)
            w = int(sch.width * (.55 + .45 * ease(t)))      # starts close and pulls back
            h = int(w * 830 / W)
            x, y = int((sch.width - w) * .03), int((sch.height - h) * .12)
            im.paste(sch.crop((x, y, x + w, y + h)).resize((W, 830), Image.LANCZOS), (0, 220))
            heading(d, "The driver board starts as a circuit", "102 parts. KiCad checks every connection")
        elif i < n[0] + n[1]:
            t = (i - n[0]) / (n[1] - 1)
            for j, ((_, name, note, col), pic) in enumerate(zip(LAYERS, copper)):
                a = ease((t - .03 - j * .11) / .12)
                if a > 0:
                    s = 440
                    x, y = 215 + (j % 3) * 530, 200 + (j // 3) * 440 + int(30 * (1 - a))
                    q = pic.resize((s - 60, s - 60), Image.LANCZOS)
                    q.putalpha(q.getchannel("A").point(lambda v: int(v * a)))
                    im.paste(q, (x, y), q)
                    f = blend(a)
                    d.text((x + s / 2 - 30, y + s - 62), f"{j + 1}. {name}", font=font(25, True), fill=f(INK), anchor="ma")
            heading(d, "Six layers of copper", "Three whole sheets carry the supply and ground")
        else:
            t = (i - n[0] - n[1]) / (n[2] - 1)
            p = Image.open(shots[i]).resize((1600, 1080), Image.LANCZOS)      # drawn larger for smooth edges
            im.paste(p, (W // 2 - p.width // 2 + 300, 30), p)
            back = t > .52
            a = ease((t - .55) / .1) if back else 1 - ease((t - .42) / .08)
            title, rows = (("The cover side", ["Six transistors", "Driver chip", "Plugs and wires"]) if back else
                           ("The motor side", ["Encoder in the centre", "Processor", "Storage capacitors"]))
            heading(d, "One round board, 53 mm across", "Sits on the back of the motor")
            f = blend(a)
            d.text((92, 330), title, font=font(42, True), fill=f(COPPER))
            for j, r in enumerate(rows):
                d.text((94, 400 + 48 * j), r, font=font(27), fill=f(GREY))
        return im

    if test:
        (OUT / "test").mkdir(exist_ok=True)
        for k, i in enumerate(pick):
            frame(i).save(OUT / f"test/board{k + 1}.png")
        return
    ff = shutil.which("ffmpeg") or "C:/ffmpeg/ffmpeg-8.1.1-full_build/bin/ffmpeg.exe"
    p = subprocess.Popen([ff, "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-",
                          "-c:v", "libx264", "-crf", "16", "-pix_fmt", "yuv420p", str(OUT / "board.mp4")], stdin=subprocess.PIPE)
    for i in range(sum(n)):
        p.stdin.write(frame(i).tobytes())
    p.stdin.close()
    if p.wait():
        raise RuntimeError("ffmpeg failed")


if __name__ == "__main__":
    main("--test" in sys.argv)
