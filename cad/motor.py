"""Builds the whole motor in FreeCAD, checks that it fits, and exports it.

Run:  freecadcmd cad/motor.py      then run cad/colours.py inside FreeCAD to colour the saved model.
Core, magnet and winding sizes come from sim/motor_fem.py.

Millimetres. The shaft is the z axis, the output end is up, and z = 0 is the back of the base.
"""
import json
import math
import os
import sys

import FreeCAD as App
import Part
from FreeCAD import Vector as V

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "sim"))
from motor_fem import P  # noqa: E402

# ---- Sizes ----
Z0, Z1 = 10.0, 10.0 + P["stack"]            # core and magnets
WIRE, INSUL = 0.95, 0.25                    # wire with enamel (0.87 bare); tooth insulation
R_RING = P["r_rotor"]
BRG = dict(d=6.0, D=12.0, w=4.0)            # MR126ZZ
ENC_GAP = 1.0                               # magnet face to encoder chip
MAGNET_FACE = -5.5
CHIP_H = 1.2
BOARD_TOP = MAGNET_FACE - ENC_GAP - CHIP_H
BOARD_T, BOARD_R = 1.6, 26.5
SKIRT, COVER = -14.0, -18.0                 # open end of the base, back of the cover
# Where the board screws onto the wires, so it can be swapped without soldering (same places as pcb/driver/placement.py).
# x, y, and the direction the wire leaves. Motor wires stay on their posts; supply wires go under the screw heads.
PHASE_ENDS = dict(J3=(-16.41, 11.07, 50), J4=(14.99, 8.83, 107), J5=(-4.64, -18.63, 86))
SUPPLY_ENDS = dict(J1=(17.30, 3.70, 0), J2=(16.42, -1.75, -20))
HOT = [(*[r * f(math.radians(a)) for f in (math.cos, math.sin)], a) for a, r in ((146, 15.0), (30.5, 12.7), (256, 14.1))]    # transistor pairs
PAD = 0.8                                   # soft 1 mm thermal pads, pressed to this between the hot parts and the cover
HOT_H = dict(driver=0.80, transistor=0.97)  # height of those parts above the board, from their KiCad models
LUG_T, LUG_R, LUG_HOLE = 0.79, 2.31, 1.18    # M2 ring terminal, TE 320677

UP = V(0, 0, 1)
DENS = dict(steel=7.85, core=7.6 * 0.95, copper=8.96, alu=2.70, magnet=7.5, plastic=1.3,
            brass=8.5, board=1.9, stainless=7.9, pad=3.2)


def cyl(r, z0, z1, x=0, y=0):
    return Part.makeCylinder(r, z1 - z0, V(x, y, z0))


def tube(ro, ri, z0, z1):
    return cyl(ro, z0, z1).cut(cyl(ri, z0, z1))


def pol(r, deg, z=0):
    return V(r * math.cos(math.radians(deg)), r * math.sin(math.radians(deg)), z)


def spin(shape, deg):
    s = shape.copy()
    s.rotate(V(0, 0, 0), UP, deg)
    return s


def fuse(shapes):
    return shapes[0].multiFuse(shapes[1:]).removeSplitter()


def arc_face(ri, ro, half, z):
    """Ring segment centred on the x axis."""
    e = [Part.Arc(pol(ri, -half, z), pol(ri, 0, z), pol(ri, half, z)).toShape(),
         Part.makeLine(pol(ri, half, z), pol(ro, half, z)),
         Part.Arc(pol(ro, half, z), pol(ro, 0, z), pol(ro, -half, z)).toShape(),
         Part.makeLine(pol(ro, -half, z), pol(ri, -half, z))]
    return Part.Face(Part.Wire(e))


# ---- Stationary parts ----
def core():
    """Laminated core: the same outline as the magnetic simulation."""
    rs, r1 = P["r_stator"], P["r_stator"] - P["tip_h"]
    r2, r3 = r1 - P["tip_slope"], P["r_slot"]
    half = lambda r, w: math.degrees(math.asin(w / 2 / r))
    pitch, edges = 360 / P["slots"], []
    for k in range(P["slots"]):
        c = (k + 0.5) * pitch
        o0, o1 = half(rs, P["slot_open"]), half(r1, P["slot_open"])
        a2, a3 = pitch / 2 - half(r2, P["tooth_w"]), pitch / 2 - half(r3, P["tooth_w"])
        q = [pol(rs, c - o0), pol(r1, c - o1), pol(r2, c - a2), pol(r3, c - a3)]
        w = [pol(r3, c + a3), pol(r2, c + a2), pol(r1, c + o1), pol(rs, c + o0)]
        edges += [Part.makeLine(a, b) for a, b in zip(q, q[1:])]
        edges.append(Part.Arc(q[-1], pol(r3, c), w[0]).toShape())
        edges += [Part.makeLine(a, b) for a, b in zip(w, w[1:])]
        edges.append(Part.Arc(w[-1], pol(rs, c + pitch / 2), pol(rs, c + pitch - o0)).toShape())
    face = Part.Face(Part.Wire(Part.__sortEdges__(edges)))
    s = face.extrude(V(0, 0, P["stack"])).cut(cyl(P["r_bore"], 0, P["stack"]))
    s.translate(V(0, 0, Z0))
    return s


def loop(r, y, h, rad):
    """One turn of wire around a tooth lying along x."""
    zc = (Z0 + Z1) / 2
    p = lambda a, b: V(r, a, zc + b)
    k = rad * (1 - math.sqrt(0.5))
    e = []
    for sy, sz in ((1, 1), (-1, 1), (-1, -1), (1, -1)):
        a, b = p(sy * y, sz * (h - rad)), p(sy * (y - rad), sz * h)
        if (sy, sz) in ((-1, 1), (1, -1)):
            a, b = b, a
        e.append(Part.Arc(a, p(sy * (y - k), sz * (h - k)), b).toShape())
    c = [(x.valueAt(x.FirstParameter), x.valueAt(x.LastParameter)) for x in e]
    path = []
    for i in range(4):
        path += [e[i], Part.makeLine(c[i][1], c[(i + 1) % 4][0])]
    start = c[3][1]
    mid = Part.makeLine(c[3][1], c[0][0])
    prof = Part.Wire(Part.makeCircle(WIRE / 2, start, mid.tangentAt(mid.FirstParameter)))
    return Part.Wire([path[-1]] + path[:-1]).makePipeShell([prof], True, True)


def coil():
    """15 turns in three layers of 8, 5 and 2, each layer sitting in the grooves of the last."""
    y0 = P["tooth_w"] / 2 + INSUL + WIRE / 2
    h0 = P["stack"] / 2 + INSUL + WIRE / 2
    top = P["r_stator"] - P["tip_h"] - P["tip_slope"] - INSUL - WIRE / 2
    step, turns = WIRE * math.sqrt(3) / 2 + 0.002, []
    for layer, n in enumerate((8, 5, 2)):
        for i in range(n):
            turns.append(loop(top - (i + (layer == 1) / 2) * (WIRE + 0.002), y0 + layer * step,
                              h0 + layer * step, 0.8 + layer * step))
    assert len(turns) == P["turns"]
    return Part.makeCompound(turns)


def insulator():
    y, t = P["tooth_w"] / 2, INSUL - 0.02
    r2 = P["r_stator"] - P["tip_h"] - P["tip_slope"]
    r0, r1 = P["r_slot"] + 0.6, math.sqrt(r2 ** 2 - y ** 2) - 0.02      # stops at the tooth tip
    a = Part.makeBox(r1 - r0, 2 * (y + t), P["stack"] + 2 * t, V(r0, -y - t, Z0 - t))
    return a.cut(Part.makeBox(r1 - r0, 2 * y, P["stack"], V(r0, -y, Z0)))


def base():
    s = fuse([cyl(30, 0, 4), tube(30, 28, 4, 7), tube(30, 27.5, SKIRT, 0),
              cyl(10, 4, Z0), cyl(P["r_bore"], Z0, 27)]
             + [cyl(3.2, SKIRT, 0, *pol(24.6, 45 + 90 * k)[:2]) for k in range(4)]     # cover screws
             + [cyl(2.6, BOARD_TOP, 0, *pol(22.5, 90 * k)[:2]) for k in range(4)])     # board posts
    cuts = [cyl(6, -1, 5.5), cyl(5.25, 5, 23.5), cyl(6, 23, 28)]                        # bearing seats
    cuts += [cyl(1.25, SKIRT, SKIRT + 9, *pol(24.6, 45 + 90 * k)[:2]) for k in range(4)]
    cuts += [cyl(1.0, BOARD_TOP, BOARD_TOP + 6, *pol(22.5, 90 * k)[:2]) for k in range(4)]
    cuts += [spin(arc_face(17.5, 20.5, 9, -1).extrude(V(0, 0, 6)), a) for a in (54, 126, 232)]        # phase wires
    cuts += [cyl(0.85, -1, 3.1, x, y) for x, y in pegs()]
    cuts.append(spin(arc_face(24, 32, 12, -13.6).extrude(V(0, 0, 5.4)), -8))            # supply wires
    plug = Part.makeBox(8, 17, 5.4, V(24, -8.5, -13.6))                                 # power and data plugs
    cuts.append(spin(plug, 22.5))
    return s.cut(cuts[0].multiFuse(cuts[1:]))


def pegs():
    """Two pegs hold each wire post in the base, so it cannot turn with its screw."""
    out = []
    for x, y, _ in [*PHASE_ENDS.values(), *SUPPLY_ENDS.values()]:
        a = math.degrees(math.atan2(y, x)) + 90
        out += [(x + pol(s, a).x, y + pol(s, a).y) for s in (-1.8, 1.8)]
    return out


def ends():
    """Insulated posts, their threaded inserts, the ring terminals on both sets of wires, and the screws."""
    post, brass, screws, motor_side, supply_side = [], [], [], [], []

    def lug(x, y, a, z, up):
        ring = cyl(LUG_R, z, z + LUG_T).cut(cyl(LUG_HOLE, z - 1, z + 2))
        neck = Part.makeBox(3.2, 2.4, LUG_T, V(LUG_HOLE + .5, -1.2, z))
        barrel = Part.makeCylinder(1.45, 5.3, V(3.7, 0, z + 1.45 if up else z + LUG_T - 1.45), V(1, 0, 0))
        s = spin(ring.fuse([neck, barrel]).removeSplitter(), a)
        s.translate(V(x, y, 0))
        return s
    for group, supply in ((PHASE_ENDS, False), (SUPPLY_ENDS, True)):
        for x, y, a in group.values():
            top = BOARD_TOP if supply else BOARD_TOP + LUG_T
            post.append(cyl(2.7 if supply else 2.9, top, 0, x, y).cut(cyl(1.62, top - 1, top + 5.2, x, y)))
            brass.append(cyl(1.6, top, top + 4.7, x, y).cut(cyl(1.0, top - 1, top + 5, x, y)))
            back = BOARD_TOP - BOARD_T
            (supply_side if supply else motor_side).append(lug(x, y, a, back - LUG_T, False) if supply else lug(x, y, a, BOARD_TOP, True))
            screws.append(screw(2, 3.8, 1.3, 6).translated(V(x, y, back - LUG_T if supply else back)))
    post = post[0].multiFuse(post[1:] + [cyl(0.8, 0, 3, x, y) for x, y in pegs()])
    return post, *(Part.makeCompound(s) for s in (brass, motor_side, supply_side, screws))


def lands(cover_side):
    """Over the hot parts of the board, the six transistors and the driver chip: raised blocks of the cover, or the soft pads on them."""
    g, back, out = 0.3 if cover_side else 0, BOARD_TOP - BOARD_T, []
    for x, y, a, w, l, h in [(0, 0, 0, 7, 7, HOT_H["driver"])] + [(*q, 3.3, 7.4, HOT_H["transistor"]) for q in HOT]:
        z0, z1 = (SKIRT - 1, back - h - PAD) if cover_side else (back - h - PAD, back - h)
        b = Part.makeBox(w + 2 * g, l + 2 * g, z1 - z0, V(-w / 2 - g, -l / 2 - g, z0))
        b.rotate(V(0, 0, 0), UP, a)
        out.append(b.translated(V(x, y, 0)))
    return out


def cover():
    s = cyl(30, COVER, SKIRT)
    holes = []
    for k in range(4):
        x, y = pol(24.6, 45 + 90 * k)[:2]
        holes += [cyl(1.6, COVER, SKIRT, x, y),
                  Part.makeCone(3.1, 1.6, 1.5, V(x, y, COVER))]                         # countersinks
        holes.append(cyl(1.25, COVER, SKIRT, *pol(16, 90 * k)[:2]))                     # M3 mounting threads
    s = s.cut(holes[0].multiFuse(holes[1:]))
    return fuse([s] + lands(True))


def board():
    s = cyl(BOARD_R, BOARD_TOP - BOARD_T, BOARD_TOP)
    cut = [cyl(3.7, -20, 0, *pol(24.6, 45 + 90 * k)[:2]) for k in range(4)]
    cut += [cyl(1.1, -20, 0, *pol(22.5, 90 * k)[:2]) for k in range(4)]
    cut += [cyl(1.1, -20, 0, x, y) for x, y, _ in [*PHASE_ENDS.values(), *SUPPLY_ENDS.values()]]
    return s.cut(cut[0].multiFuse(cut[1:]))


def screw(d, head_d, head_h, length, countersunk=False):
    """Points up, with the underside of its head (or the flat face, if countersunk) at z = 0."""
    if countersunk:
        return Part.makeCone(head_d / 2, d / 2, head_h).fuse(cyl(d / 2, head_h, length))
    return cyl(head_d / 2, -head_h, 0).fuse(cyl(d / 2, 0, length))


# ---- Turning parts ----
def magnet():
    half = 180 / P["poles"] * P["pole_arc"]
    return arc_face(P["r_mag_in"], P["r_mag_out"], half, Z0).extrude(V(0, 0, P["stack"]))


def bell():
    s = fuse([cyl(R_RING, 31, 34), tube(P["r_mag_out"], 25.9, 29, 31), cyl(8, 34, 40), cyl(4.2, 27, 31)])
    s = s.makeFillet(1.2, [e for e in s.Edges if abs(e.BoundBox.ZMin - 34) < 1e-6 and abs(e.BoundBox.ZMax - 34) < 1e-6
                           and hasattr(e.Curve, "Radius") and abs(e.Curve.Radius - 30) < 1e-6])
    win = arc_face(10.5, 23.5, 17, 28).extrude(V(0, 0, 8))
    win = win.makeFillet(1.8, [e for e in win.Edges if e.BoundBox.ZLength > 7 and e.BoundBox.DiagonalLength < 8.1])
    cuts = [spin(win, 360 / 7 * k) for k in range(7)] + [cyl(3, 20, 45)]
    for a in (0, 90):                                                                    # set screws
        cuts.append(spin(Part.makeCylinder(1.25, 9, V(0, 0, 37), V(1, 0, 0)), a))
    return s.cut(cuts[0].multiFuse(cuts[1:]))


def shaft():
    s = fuse([cyl(3, 0, 52), cyl(2, -2, 0)])
    s = s.cut(tube(4, 2.65, 0.55, 1.0))                                                  # clip groove
    s = s.cut(Part.makeBox(2, 8, 10, V(2.5, -4, 42)))                                    # flat for the load
    return s.makeChamfer(0.4, [e for e in s.Edges if e.BoundBox.ZMin > 51.9])


def bearing(z):
    r, R, w = BRG["d"] / 2, BRG["D"] / 2, BRG["w"]
    return Part.makeCompound([tube(R, R - 0.7, z, z + w), tube(r + 0.7, r, z, z + w),
                              tube(R - 0.72, r + 0.75, z + 0.2, z + w - 0.2)])


def clip():
    return tube(4.3, 2.66, 0.57, 0.98).cut(Part.makeBox(6, 3, 2, V(0, -1.5, 0)))


def parts():
    """name, shape, material, colour, turns with the shaft?"""
    c, ins, m = coil(), insulator(), magnet()
    grey, dark, cu = (0.78, 0.79, 0.80), (0.20, 0.21, 0.23), (0.69, 0.41, 0.20)
    pitch = 360 / P["slots"]
    cup = cyl(4, -4.9, -0.05).cut(cyl(2, -2, 1)).cut(cyl(3, -6, -3))
    csk = screw(3, 6, 1.5, 10, True)
    csk.translate(V(0, 0, COVER))
    pan = screw(2, 3.8, 1.3, 5)
    pan.translate(V(0, 0, BOARD_TOP - BOARD_T))
    post, brass, motor_side, supply_side, screws = ends()
    return [
        ("Cover", cover(), "alu", (0.30, 0.31, 0.33), False),
        ("Thermal_pads", Part.makeCompound(lands(False)), "pad", (0.85, 0.55, 0.62), False),
        ("Cover_screws", Part.makeCompound([csk.translated(pol(24.6, 45 + 90 * k)) for k in range(4)]),
         "steel", dark, False),
        ("Board", board(), "board", (0.10, 0.36, 0.22), False),
        ("Encoder_chip", Part.makeBox(4.4, 5, CHIP_H, V(-2.2, -2.5, BOARD_TOP)), "plastic", (0.08, 0.08, 0.09), False),
        ("Board_screws", Part.makeCompound([pan.translated(pol(22.5, 90 * k)) for k in range(4)]),
         "steel", grey, False),
        ("Base", base(), "alu", (0.30, 0.31, 0.33), False),
        ("Core", core(), "core", (0.55, 0.57, 0.60), False),
        ("Insulation", Part.makeCompound([spin(ins, pitch * k) for k in range(P["slots"])]), "plastic",
         (0.93, 0.90, 0.82), False),
        ("Coils", Part.makeCompound([spin(c, pitch * k) for k in range(P["slots"])]), "copper", cu, False),
        ("Bearing_back", bearing(1.0), "steel", grey, False),
        ("Spring_washer", tube(5.9, 5.3, 5.05, 5.45), "steel", dark, False),
        ("Bearing_front", bearing(23.0), "steel", grey, False),
        ("Clip", clip(), "steel", dark, True),
        ("Encoder_magnet_holder", cup, "brass", (0.80, 0.66, 0.30), True),
        ("Encoder_magnet", cyl(3, -5.5, -3), "magnet", (0.62, 0.64, 0.68), True),
        ("Magnets_N", Part.makeCompound([spin(m, 360 / P["poles"] * k) for k in range(0, P["poles"], 2)]),
         "magnet", (0.62, 0.64, 0.68), True),
        ("Magnets_S", Part.makeCompound([spin(m, 360 / P["poles"] * k) for k in range(1, P["poles"], 2)]),
         "magnet", (0.45, 0.47, 0.51), True),
        ("Rotor_ring", tube(R_RING, P["r_mag_out"], 8, 31), "steel", (0.36, 0.37, 0.40), True),
        ("Bell", bell(), "alu", (0.69, 0.41, 0.20), True),
        ("Shaft", shaft(), "stainless", (0.80, 0.81, 0.83), True),
        ("Wire_posts", post, "plastic", (0.93, 0.90, 0.82), False),
        ("Post_threads", brass, "brass", (0.80, 0.66, 0.30), False),
        ("Motor_wire_ends", motor_side, "copper", cu, False),
        ("Supply_wire_ends", supply_side, "copper", cu, False),
        ("Wire_screws", screws, "steel", grey, False),
    ]


def overlap(a, b):
    """Shared volume of two shapes, solid by solid."""
    v = 0.0
    for s in a.Solids:
        for t in b.Solids:
            if s.BoundBox.intersect(t.BoundBox):
                v += s.common(t).Volume
    return v


def check(items):
    sh = {n: s for n, s, *_ in items}
    bad = [n for n, s in sh.items() if not s.isValid()]
    coils = sh.pop("Coils")
    names, clash = list(sh), {}
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if sh[a].BoundBox.intersect(sh[b].BoundBox):
                v = overlap(sh[a], sh[b])
                if v > 0.01 and (a, b) not in (("Cover_screws", "Base"), ("Post_threads", "Wire_screws")):     # screw threads overlap on purpose
                    clash[f"{a} / {b}"] = round(v, 3)
    # Coils repeat every 30 degrees, so one coil against everything near it is enough
    one, two = (Part.makeCompound(coils.Solids[P["turns"] * k:P["turns"] * (k + 1)]) for k in (0, 1))
    ring = Part.makeCompound([sh["Magnets_N"], sh["Magnets_S"]])
    gap = lambda a, b: round(a.distToShape(b)[0], 3)
    turns = one.Solids
    gaps = {
        "air gap (core to magnets)": gap(sh["Core"], ring),
        "coil to next coil": gap(one, two),
        "coil to core": gap(one, sh["Core"]),
        "turn to turn, smallest": min(gap(turns[i], turns[j]) for i in range(len(turns)) for j in range(i)
                                      if turns[i].BoundBox.intersect(turns[j].BoundBox)),
        "coil to bell": gap(one, sh["Bell"]),
        "coil to base": gap(one, sh["Base"]),
        "coil to magnets": gap(one, ring),
        "rotor ring to base": gap(sh["Rotor_ring"], sh["Base"]),
        "bell to base": gap(sh["Bell"], sh["Base"]),
        "encoder magnet to chip": gap(sh["Encoder_magnet"], sh["Encoder_chip"]),
        "magnet holder to base": gap(sh["Encoder_magnet_holder"], sh["Base"]),
        "clip to base": gap(sh["Clip"], sh["Base"]),
        "board to cover, at the raised lands": gap(sh["Board"], sh["Cover"]),
    }
    return bad, clash, gaps


def inertia(items):
    """Mass (kg), centre (m) and inertia about that centre (kg m2) of several parts together."""
    M, first, about = 0.0, V(0, 0, 0), [[0.0] * 3 for _ in range(3)]
    for _, shape, mat, *_ in items:
        rho = DENS[mat] * 1e-6                              # kg/mm3
        for s in shape.Solids:
            m, c, J = s.Volume * rho, s.CenterOfMass, s.MatrixOfInertia
            J = [[J.A11, J.A12, J.A13], [J.A21, J.A22, J.A23], [J.A31, J.A32, J.A33]]
            M += m
            first += c * m
            for i in range(3):
                for j in range(3):
                    about[i][j] += J[i][j] * rho + m * ((c.dot(c) if i == j else 0) - c[i] * c[j])
    c = first * (1 / M)
    for i in range(3):
        for j in range(3):
            about[i][j] -= M * ((c.dot(c) if i == j else 0) - c[i] * c[j])
    return dict(mass=M, centre=[x * 1e-3 for x in c], inertia=[[x * 1e-6 for x in row] for row in about])


def export_mujoco(items):
    """Writes sim/model/motor.xml with light meshes. The weights come from the exact shapes."""
    import MeshPart
    where = os.path.join(ROOT, "sim", "model")
    os.makedirs(os.path.join(where, "meshes"), exist_ok=True)
    props = {k: inertia([i for i in items if i[4] == t]) for k, t in (("stationary", False), ("turning", True))}
    json.dump(props, open(os.path.join(where, "mass.json"), "w"), indent=2)
    n6 = lambda v: " ".join(f"{x:.6g}" for x in v)

    def body(kind):
        q = props[kind]
        J = q["inertia"]
        out = [f'<inertial pos="{n6(q["centre"])}" mass="{q["mass"]:.6g}" fullinertia="'
               f'{n6((J[0][0], J[1][1], J[2][2], J[0][1], J[0][2], J[1][2]))}"/>']
        for n, _, _, col, turns in items:
            if turns == (kind == "turning"):
                for k in range(P["slots"] if n == "Coils" else 1):
                    out.append(f'<geom name="{n}{k or ""}" mesh="{n}" rgba="{n6(col)} 1"'
                               + (f' euler="0 0 {360 / P["slots"] * k:g}"' if k else "") + "/>")
        return ("\n" + " " * 8).join(out)

    for n, s, *_ in items:
        if n == "Coils":
            s = Part.makeCompound(s.Solids[:P["turns"]])
        MeshPart.meshFromShape(Shape=s, LinearDeflection=0.1, AngularDeflection=0.7).write(
            os.path.join(where, "meshes", n + ".stl"))
    meshes = "\n    ".join(f'<mesh name="{i[0]}" file="{i[0]}.stl" scale="0.001 0.001 0.001"/>' for i in items)
    open(os.path.join(where, "motor.xml"), "w", newline="\n").write(f"""<!-- Made by cad/motor.py: do not edit by hand -->
<mujoco model="diy_motor">
  <compiler angle="degree" meshdir="meshes" autolimits="true"/>
  <default>
    <geom type="mesh" contype="0" conaffinity="0" group="1"/>
  </default>
  <asset>
    {meshes}
  </asset>
  <worldbody>
    <body name="motor">
      {body("stationary")}
      <body name="rotor">
        <joint name="shaft" type="hinge" axis="0 0 1"/>
        {body("turning")}
      </body>
    </body>
  </worldbody>
  <actuator>
    <motor name="torque" joint="shaft" gear="1"/>
  </actuator>
</mujoco>
""")


def main():
    items = parts()
    bad, clash, gaps = check(items)
    mass = {n: s.Volume * 1e-3 * DENS[m] for n, s, m, *_ in items}
    rep = dict(outside_mm=dict(diameter=2 * R_RING, length_without_shaft=40 - COVER, shaft_length_out=12),
               invalid_shapes=bad, overlaps_mm3=clash, clearances_mm=gaps,
               wire_length_per_phase_m=sum(s.Volume for s in next(s for n, s, *_ in items if n == "Coils").Solids) / (math.pi * WIRE ** 2 / 4) / 3e3,
               mass_g={k: round(v, 2) for k, v in mass.items()}, total_mass_g=round(sum(mass.values()), 1))
    here = os.path.join(ROOT, "cad")
    out = os.path.join(here, "export")
    os.makedirs(out, exist_ok=True)
    json.dump(rep, open(os.path.join(here, "fit_check.json"), "w"), indent=2)

    if "motor" in App.listDocuments():
        App.closeDocument("motor")
    doc = App.newDocument("motor")
    fixed = doc.addObject("App::Part", "Stationary")
    turning = doc.addObject("App::Part", "Turning")
    info = []
    for n, s, m, col, moves in items:
        o = doc.addObject("Part::Feature", n)
        o.Shape, o.Label = s, n.replace("_", " ")
        (turning if moves else fixed).addObject(o)
        info.append(dict(name=n, material=m, color=col, turns=moves))
    doc.recompute()
    doc.saveAs(os.path.join(here, "motor.FCStd"))
    json.dump(info, open(os.path.join(here, "parts.json"), "w"), indent=1)
    import Import
    Import.export([fixed, turning], os.path.join(out, "motor.step"))
    export_mujoco(items)
    import MeshPart
    mesh = os.path.join(here, "out")                       # for the film; not kept in Git
    os.makedirs(mesh, exist_ok=True)
    os.makedirs(os.path.join(mesh, "cut"), exist_ok=True)
    sh = {n: s for n, s, *_ in items}
    Part.makeCompound([sh["Shaft"], sh["Bell"], sh["Rotor_ring"]]).exportStep(os.path.join(mesh, "rotor.step"))   # for strength.py
    quarter = Part.makeBox(60, 60, 120, V(0, -60, -40))    # taken away to show the inside
    for n, s, *_ in items:
        c = s if n == "Shaft" else Part.makeCompound([
            x.cut(quarter) if x.BoundBox.intersect(quarter.BoundBox) else x for x in s.Solids])
        if c.Solids:
            MeshPart.meshFromShape(Shape=c, LinearDeflection=0.03, AngularDeflection=0.3).write(
                os.path.join(mesh, "cut", n + ".stl"))
        if n == "Coils":                                   # one coil; the film turns copies into place
            s = Part.makeCompound(s.Solids[:P["turns"]])
        MeshPart.meshFromShape(Shape=s, LinearDeflection=0.03, AngularDeflection=0.3).write(
            os.path.join(mesh, n + ".stl"))
    print(json.dumps(rep, indent=1))


main()
