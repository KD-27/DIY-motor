"""Where every part of the driver board sits: x, y in mm from the shaft axis, seen from the motor, turn in degrees, side.

F is the side facing the motor (encoder, processor, large capacitors). B faces the cover (power parts, plugs).
Each half bridge is laid out along the line from the centre to its phase wire.
"""
import json
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
with open(os.path.join(HERE, "driver.json")) as f:
    NETS = {p["ref"]: p["nets"] for p in json.load(f)["parts"]}

# --- Outline, the same numbers as cad/motor.py: 53 mm disc with four notches for the cover's screw posts
R, NOTCH_AT, NOTCH_R, HOLE_AT = 26.5, 24.6, 3.7, 22.5
SIZE = (2 * R, 2 * R, R)
NOTCHES = [(NOTCH_AT * math.cos(math.radians(a)), NOTCH_AT * math.sin(math.radians(a))) for a in (45, 135, 225, 315)]


def polar(r, a):
    return r * math.cos(math.radians(a)), r * math.sin(math.radians(a))


def inside(x, y, margin=0.):
    return math.hypot(x, y) < R - margin and all(math.hypot(x - u, y - v) > NOTCH_R + margin for u, v in NOTCHES)


_half = math.degrees(math.acos((R ** 2 + NOTCH_AT ** 2 - NOTCH_R ** 2) / (2 * R * NOTCH_AT)))
OUTLINE = []
for _a in (45, 135, 225, 315):
    OUTLINE.append((polar(R, _a - _half), polar(NOTCH_AT - NOTCH_R, _a), polar(R, _a + _half)))
    OUTLINE.append((polar(R, _a + _half), polar(R, _a + 45), polar(R, _a + 90 - _half)))

LAYERS = 6                 # F signals, 1 ground, 2 signals and 3.3 V, 3 supply, 4 ground, B power
WHOLE = ["1", "3", "4"]    # no tracks on these
ZOOM = .9
PASSES, MINUTES, SPARE = 12, 40, .01
MIN_VIA, MIN_TRACK, MIN_RING = .45, .15, .1
CLASSES = {                # name: track, clearance, via, drill, nets
    "Default": (.15, .13, .5, .25, []),
    "Gate": (.25, .13, .5, .25, ["/GH?", "/GL?", "/PH_?", "/CPH", "/CPL", "/VCP"]),
    "Power": (.25, .13, .6, .3, ["/VBUS", "/3V3", "/SW"]),
}
B = "B"
PLACE, ZONES, VIAS, KEEP, TRACKS, LATE, MORE, LINKS = {}, [], [], [], [], [], [], []
ZONES += [("GND", "F", None), ("GND", "1", None), ("3V3", "2", None), ("VBUS", "3", None, 0, True), ("GND", "4", None), ("GND", "B", None)]

for i, a in enumerate((0, 90, 180, 270)):
    PLACE["H%d" % (i + 1)] = (*polar(HOLE_AT, a), 0)
    for side, r in (("F", 2.8), ("B", 2.2)):                     # aluminium post in front, screw head behind
        x, y = polar(HOLE_AT, a)
        KEEP.append((side, [(x + polar(r, k)[0], y + polar(r, k)[1]) for k in range(0, 360, 30)]))

# --- Encoder on the axis, driver chip right behind it
PLACE["U3"] = (0, 0, 0)
PLACE["C32"], PLACE["C33"], PLACE["R12"] = (4.75, .1, 270), (6.1, .1, 270), (-4.75, 2.2, 90)
PLACE["U1"] = (0, 0, 270, B)
VIAS += [("GND", x, y) for x in (-1.5, -.5, .5, 1.5) for y in (-1.5, -.5, .5, 1.5)]

# --- Half bridges: axis angle, wire hole radius, side of the upper transistor, how far out the transistors sit
PHASE = {"A": (146, 19.8, 1, 15.0, ("C4", "C5", "C6")), "B": (30.5, 17.4, -1, 12.7, ("C7", "C8", "C9")), "C": (256, 19.2, 1, 14.1, ("C10", "C11", "C37"))}
for k, (p, (th, hole, m, vq, caps)) in enumerate(PHASE.items()):
    def at(u, v, th=th, m=m):
        (rx, ry), u = polar(1, th), u * m
        return round(rx * v - ry * u, 3), round(ry * v + rx * u, 3)

    def area(net, layer, u0, v0, u1, v1, pr=2, solid=True):
        ZONES.append((net, layer, [at(u0, v0), at(u1, v0), at(u1, v1), at(u0, v1)], pr, solid))
    n, up, low = 100 * (k + 1), "Q%d" % (2 * k + 1), "Q%d" % (2 * k + 2)
    vc = vq - 4.35
    PLACE[up], PLACE[low] = (*at(2.05, vq), th + 180, B), (*at(-2.05, vq), th, B)
    PLACE["J%d" % (k + 3)] = (*at(0, hole), 22.5 if p == "B" else th, B)
    PLACE["R%d" % (n + 1)] = (*at(-2.05, vc), th + 180, B)       # pad 1 (SP) outwards, ground inwards
    PLACE["NT%d" % (k + 1)] = (*at(-3.55, vc - 1.75), th + 180, B)
    for c, u in zip(caps, (.95, 4.3, 7.65)):
        PLACE[c] = (*at(u, vc), th + 180, B)                       # supply outwards, ground inwards
    ZONES.append(("PH_" + p, "B", [at(*q) for q in ((-3.9, vq - .75), (.35, vq - .75), (.35, vq + .95), (3.9, vq + .95), (3.9, hole + 1.7), (-3.9, hole + 1.7))], 2, True))
    area("SP" + p, "B", -3.9, vc + .75, -.3, vq - 1.0)
    area("VBUS", "B", .15, vc + .75, 8.4, vq + .3, 1)
    # each - sense line starts on its resistor's own pad, not in the ground copper beside it (checked by sense.py)
    LATE.append(("GND", "B", [at(-2.05 + u, vc - 1.46 + v) for u, v in ((-1.3, -.95), (1.3, -.95), (1.3, .95), (-1.3, .95))], 3, True))
    LINKS.append(("NT%d.1" % (k + 1), "R%d.2" % (n + 1)))
    # heat and current into the inner copper
    VIAS += [("VBUS", *at(u, vq - 2.02), .5, .25) for u in (.5, 1.2, 1.9, 2.6, 3.3, 4.0, 4.7, 5.4, 6.8, 7.5, 8.2)]
    VIAS += [("VBUS", *at(u, vq - 1.2), .5, .25) for u in (4.7, 5.4, 6.1)]
    VIAS += [("GND", *at(u + d, vc - 2.45), .5, .25) for u in (-2.05, .95, 4.3, 7.65) for d in (-.8, 0, .8)]
    area("PH_" + p, "F", -3.9, vq + 2.2, 3.9, hole + 1.7)
    VIAS += [("PH_" + p, *at(u, vq + 2.5)) for u in (-3.2, -2.4, -1.6, 2.4, 3.2)]

# --- 24 V input: wires come in under the board from the opening at 22.5 degrees
def local(x, y, a=22.5):
    (c, s) = polar(1, a)
    return round(x * c - y * s, 3), round(x * s + y * c, 3)


PLACE["J1"], PLACE["J2"] = (*local(17.4, -3.2), 0, B), (*local(14.5, -7.9), 0, B)
PLACE["J6"] = (*local(22.95, 1.15), 22.5 - 90, B)
PLACE["D1"] = (19.3, -8.6, 72, B)
PLACE["C1"], PLACE["C2"], PLACE["C3"] = (6.6, 14.6, 335), (-3.6, 15.4, 12), (-14.8, -5.6, 100)

# --- 3.3 V supply, left of the driver chip
PLACE["C19"] = (-4.95, .1, 90, B)
PLACE["C18"] = (-5.2, 2.9, 270, B)
PLACE["D2"] = (-7.72, -1.15, 180, B)
PLACE["L1"] = (-7.9, -4.75, 270, B)
PLACE["C20"], PLACE["C21"] = (-11.35, -6.0, 270, B), (-13.45, -6.0, 270, B)
PLACE["R3"], PLACE["R4"], PLACE["R5"] = (-3.3, 6.35, 0, B), (-4.3, 5.25, 180, B), (-6.6, .8, 0)
# --- Driver chip's own parts
PLACE["C15"], PLACE["C13"], PLACE["C14"] = (-1.95, 5.0, 180, B), (-.1, 5.2, 90, B), (-.5, 6.95, 0, B)
PLACE["C16"], PLACE["C17"] = (-2.7, -5.5, 0, B), (2.3, -5.9, 90, B)

# --- Processor
MCU = (10.9, -8.6, 90)


def pin(n, cx, cy, rot, half=3.44):
    """Centre of a 48-pin chip's pad on side F, and the direction it points."""
    s, i = divmod(n - 1, 12)
    q = -2.75 + .5 * i
    x, y, dx, dy = [(-half, -q, -1, 0), (q, -half, 0, -1), (half, q, 1, 0), (-q, half, 0, 1)][s]
    c, z = polar(1, rot)
    return cx + x * c - y * z, cy + x * z + y * c, dx * c - dy * z, dx * z + dy * c


def by(ref, n, dist, shift=0., first=None):
    """A small part beside a processor pin, its pad on the same net turned towards the pin."""
    x, y, dx, dy = pin(n, *MCU)
    near = NETS[ref]["1"] == NETS["U2"][str(n)] if first is None else first
    PLACE[ref] = (round(x + dx * dist - dy * shift, 3), round(y + dy * dist + dx * shift, 3), round(math.degrees(math.atan2(dy, dx)) + (0 if near else 180)) % 360)


PLACE["U2"] = MCU
by("C25", 48, 2.2, .5), by("R9", 46, 2.2, .4), by("C24", 35, 2.5, -1.95)
by("C101", 8, 2.0, .25), by("C201", 9, 2.0, .8), by("C301", 10, 2.0, 1.35)
by("C36", 17, 1.7, -.6), by("C35", 18, 1.7, -.05), by("C27", 21, 2.25, -.2), by("C23", 23, 1.7, .15), by("C28", 21, 4.75, -.2)
by("R15", 17, 3.7, -.6), by("R14", 18, 3.7, -.05)
PLACE["FB1"] = (19.1, -6.45, 180)
PLACE["C22"], PLACE["C26"], PLACE["R6"], PLACE["C29"] = (7.6, -13.4, 180), (5.1, -4.4, 180), (4.8, -5.9, 90, B), (13.0, -15.95, 90)
PLACE["Y1"], PLACE["C30"], PLACE["C31"] = (8.3, -15.8, 0), (5.15, -16.65, 180), (11.45, -15.5, 0)
PLACE["C12"], PLACE["R1"], PLACE["R2"] = (16.05, -12.35, 0), (18.05, -11.05, 180), (18.05, -12.15, 0)
PLACE["R7"], PLACE["R8"] = (1.05, -5.9, 90, B), (-.2, -5.9, 90, B)
PLACE["R102"], PLACE["R202"], PLACE["R302"] = (3.55, -5.9, 90, B), (5.7, -3.3, 0, B), (5.7, -2.1, 0, B)

# --- CAN, next to its plug
PLACE["U4"], PLACE["C34"], PLACE["D5"] = (20.9, 9.1, 0), (20.9, 11.6, 0), (22.0, 5.3, 0)
PLACE["R13"], PLACE["JP1"] = (9.4, 20.3, 0, B), (5.6, 20.6, 0, B)

# --- Reached with the cover off: programming pads, lights
for i, (x, y) in enumerate(((-3.6, 12.3), (-1.3, 12.3), (1.0, 12.3), (3.3, 12.3), (5.6, 12.3), (1.0, 14.8), (3.3, 14.8))):
    PLACE["TP%d" % (i + 1)] = (x, y, 0, B)
PLACE["D3"], PLACE["R10"], PLACE["D4"], PLACE["R11"] = (-3.7, 15.0, 0, B), (-6.4, 15.0, 0, B), (-3.7, 16.9, 0, B), (-6.4, 16.9, 0, B)
PLACE["TH1"] = (1.4, -15.6, 0, B)
PLACE["J7"] = (-10.9, -13.9, 135)

LATE += [("GND", "B", [(3.9, 5.4), (4.9, 5.4), (4.9, 6.4), (3.9, 6.4)], 4, True)]      # closes a thin gap beside R201
SHOW = set()
SEVERITY = {"silk_edge_clearance": "ignore", "silk_over_copper": "ignore", "silk_overlap": "ignore"}    # printing only
TEXT = [("+", *local(21.2, -3.4), 1.4, "B"), ("-", *local(18.4, -7.9), 1.4, "B"), ("DIY Motor rev 1", 4.6, 17.6, .9, "B")]
TEXT += [(t, PLACE["TP%d" % (i + 1)][0], PLACE["TP%d" % (i + 1)][1] - 1.15, .6, "B") for i, t in enumerate(("3V3", "GND", "DIO", "CLK", "RST", "TX", "RX"))]
