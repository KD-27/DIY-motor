"""Puts the finished circuit board into the motor and checks that everything fits.

    "%LOCALAPPDATA%/Programs/FreeCAD 26.3/bin/freecadcmd.exe" cad/board_fit.py

Needs pcb/driver/out/driver.step (pcb/tools/layout.py driver step) and cad/export/motor.step. Writes cad/board_fit.json.
"""
import json
import os
import sys

import Import
import FreeCAD
import Part

HERE = os.path.dirname(os.path.abspath(__file__))
TOP, THICK, MAGNET = -7.7, 1.6, -5.5         # board's motor side, its thickness, encoder magnet's face (cad/motor.py)


def solids(path):
    doc = FreeCAD.newDocument("d")
    Import.insert(path, doc.Name)
    out = []
    for o in doc.Objects:
        if o.isDerivedFrom("Part::Feature") and o.Shape.Solids:
            s = o.Shape.copy()
            s.Placement = o.getGlobalPlacement()
            name = o.Label
            up = [p for p in o.InListRecursive if p.isDerivedFrom("App::Part") or p.isDerivedFrom("App::Link")]
            out.append((name, [p.Label for p in up], s))
    return out


def film(parts, pcb):
    """Meshes of the finished board, by colour, for media/film_motor.py (not kept in Git)."""
    import MeshPart
    quarter = Part.makeBox(60, 60, 120, FreeCAD.Vector(0, -60, -40))         # taken away in the cutaway
    groups = {}
    for n, up, s in parts:
        n = " ".join(up) + n
        kind = ("pcb" if s is pcb else "cans" if "CP_Elec" in n else "white" if "JST" in n else
                "tan" if "C_" in n and "Metric" in n else "metal" if "Crystal" in n else "chips")
        groups.setdefault(kind, []).append(s)
    for kind, g in groups.items():
        for cut in (False, True):
            c = [s.cut(quarter) if cut and s.BoundBox.intersect(quarter.BoundBox) else s for s in g]
            c = Part.makeCompound([s for s in c if s.Solids])
            MeshPart.meshFromShape(Shape=c, LinearDeflection=0.05, AngularDeflection=0.4).write(
                os.path.join(HERE, "out", "cut" if cut else "", "Board-%s.stl" % kind))


def main():
    # The motor model has a plain disc and block where the real board and encoder chip go: leave those two out
    motor = [(n, s) for n, up, s in solids(os.path.join(HERE, "export/motor.step"))
             if n.replace("_", " ") not in ("Board", "Encoder chip")]
    board = solids(os.path.join(HERE, "../pcb/driver/out/driver.step"))
    pcb = max(board, key=lambda q: q[2].BoundBox.XLength * q[2].BoundBox.YLength)
    lift = TOP - pcb[2].BoundBox.ZMax
    parts = []
    for n, up, s in board:
        s.translate(FreeCAD.Vector(0, 0, lift))
        parts.append((n, up, s))
    pb = pcb[2].BoundBox
    # Swapping the board: with the cover, all screws and the supply wires off, it must slide straight out without touching anything
    stays = [(n, s) for n, s in motor if not any(k in n for k in ("screws", "Cover", "Supply", "Thermal")) and s.BoundBox.ZMin < 1]
    hits, steps = {}, [.2, .5, 1, 2, 3, 4, 5, 6, 7, 8, 10, 12]
    for d in steps:
        for n, up, s in parts:
            t = s.translated(FreeCAD.Vector(0, 0, -d))
            for m, o in stays:
                if t.BoundBox.intersect(o.BoundBox) and t.common(o).Volume > .01:
                    hits.setdefault("%s / %s" % (up[0] if up else n, m), d)
    rep = dict(board_mm=[round(pb.XLength, 2), round(pb.YLength, 2), round(pb.ZLength, 2)], parts_on_board=len(parts) - 1,
               not_modelled=json.load(open(os.path.join(HERE, "../pcb/driver/out/no_body.json"))))
    near = [(n, s) for n, s in motor if s.BoundBox.ZMin < 1 and s.BoundBox.ZMax > -19]
    rep["motor_parts_checked"] = [n for n, _ in near]
    clash, tight = {}, []
    for n, up, s in parts:
        for m, t in near:
            box = s.BoundBox
            box.enlarge(1.5)
            if not box.intersect(t.BoundBox):
                continue
            v = s.common(t).Volume
            d = s.distToShape(t)[0]
            if d < 1e-6 and v < 1e-6:       # FreeCAD sometimes gives a false zero: measure again from the part's corners
                d = min(q.distToShape(t)[0] for q in s.Vertexes)
            label = "%s at (%.1f, %.1f)" % (up[0] if up else n, s.BoundBox.Center.x, s.BoundBox.Center.y)
            if v > .01:
                clash["%s / %s" % (label, m)] = round(v, 3)
            elif (n, m) != (pcb[0], "Base") and s is not pcb[2]:
                tight.append((round(d, 2), label, m))
    tight.sort()
    rep["overlaps_mm3"] = clash
    rep["closest"] = ["%.2f mm: %s to %s" % q for q in tight[:8]]
    up = [s.BoundBox.ZMax - TOP for *_, s in parts if s is not pcb[2]]
    down = [TOP - THICK - s.BoundBox.ZMin for *_, s in parts if s is not pcb[2]]
    rep["tallest_mm"] = dict(motor_side=round(max(up), 2), motor_side_room=7.7, cover_side=round(max(down), 2), cover_side_room=4.7)
    chip = min((s for *_, s in parts if s is not pcb[2] and s.BoundBox.ZMin > TOP - .3 and abs(s.BoundBox.Center.x) < .5 and abs(s.BoundBox.Center.y) < .5),
               key=lambda s: s.BoundBox.Center.Length)
    b = chip.BoundBox
    rep["lifts_out"] = dict(steps_mm=steps, touches=hits, stays_in_motor=[n for n, _ in stays])
    rep["encoder"] = dict(off_axis_mm=round((b.Center.x ** 2 + b.Center.y ** 2) ** .5, 3), gap_to_magnet_mm=round(MAGNET - b.ZMax, 2))
    rep["pass"] = not clash and not hits and rep["encoder"]["off_axis_mm"] < .05 and .7 <= rep["encoder"]["gap_to_magnet_mm"] <= 1.5
    film(parts, pcb[2])
    json.dump(rep, open(os.path.join(HERE, "board_fit.json"), "w"), indent=1)
    print(json.dumps(rep, indent=1))
    sys.stdout.flush()


main()
