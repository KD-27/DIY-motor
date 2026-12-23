"""Turn a design into a routed board. Run with KiCad's own Python:

    "C:/Program Files/KiCad/10.0/bin/python.exe" pcb/tools/layout.py driver place route finish

place: parts, outline, copper areas. route: automatic routing with freerouting.
finish: fill copper and run the design rules check. Adapted from DIY Drone (KD-27/diy-drone).
"""
import csv
import glob
import json
import math
import os
import re
import shutil
import subprocess
import sys
import zipfile

import pcbnew
from pcbnew import FromMM, VECTOR2I

HERE = os.path.dirname(os.path.abspath(__file__))
NAME = sys.argv[1]
DIR = os.path.join(HERE, "..", NAME)
OUT = os.path.join(DIR, "out")
FILE = os.path.join(DIR, NAME + ".kicad_pcb")
CLI = r"C:\Program Files\KiCad\10.0\bin\kicad-cli.exe"
SHARE = r"C:\Program Files\KiCad\10.0\share\kicad\footprints"
ROUTER = os.path.expanduser(r"~\.drone-tools\freerouting\freerouting-cli.exe")
OX, OY = 100.0, 100.0                       # board centre on the KiCad sheet
L = {"F": pcbnew.F_Cu, "B": pcbnew.B_Cu, "1": pcbnew.In1_Cu, "2": pcbnew.In2_Cu, "3": pcbnew.In3_Cu, "4": pcbnew.In4_Cu}
MODELS = {"QFN-48-1EP_7x7mm_P0.5mm_EP5.6x5.6mm.step": "${KICAD10_3DMODEL_DIR}/Package_DFN_QFN.3dshapes/QFN-48-1EP_7x7mm_P0.5mm_EP5.15x5.15mm.step"}
LIB3D = r"C:\Program Files\KiCad\10.0\share\kicad\3dmodels"
os.makedirs(OUT, exist_ok=True)
sys.path.insert(0, DIR)
with open(os.path.join(DIR, NAME + ".json")) as f:
    DATA = json.load(f)
import placement as P  # noqa: E402


def at(x, y):
    """Board coordinates: centre is 0, y points up, seen from above."""
    return VECTOR2I(FromMM(OX + x), FromMM(OY - y))


def project():
    """Design rules that JLCPCB can make, with room to spare."""
    path = os.path.join(DIR, NAME + ".kicad_pro")
    with open(path) as f:
        d = json.load(f)
    rules = {"min_clearance": min(.1, min(c[1] for c in P.CLASSES.values())), "min_track_width": getattr(P, "MIN_TRACK", .1), "min_via_diameter": getattr(P, "MIN_VIA", .45), "min_through_hole_diameter": .2, "min_via_annular_width": getattr(P, "MIN_RING", .1),
             "min_copper_edge_clearance": .25, "min_hole_clearance": .2, "min_hole_to_hole": .25, "min_text_height": .6, "min_text_thickness": .1, "min_resolved_spokes": 1}
    d.setdefault("board", {}).setdefault("design_settings", {})["rules"] = rules
    d["board"]["design_settings"]["rule_severities"] = getattr(P, "SEVERITY", {})
    base = {"bus_width": 12, "clearance": .13, "diff_pair_gap": .15, "diff_pair_via_gap": .25, "diff_pair_width": .2, "line_style": 0, "microvia_diameter": .3, "microvia_drill": .1,
            "pcb_color": "rgba(0, 0, 0, 0.000)", "schematic_color": "rgba(0, 0, 0, 0.000)", "wire_width": 6}
    cl, pat = [], []
    for i, (n, (w, c, v, h, nets)) in enumerate(P.CLASSES.items()):
        cl.append({**base, "name": n, "track_width": w, "clearance": c, "via_diameter": v, "via_drill": h, "priority": 2147483647 if n == "Default" else i})
        pat += [{"netclass": n, "pattern": k} for k in nets]
    d["net_settings"] = {"classes": cl, "meta": {"version": 4}, "netclass_patterns": pat, "netclass_assignments": None, "net_colors": None}
    with open(path, "w") as f:
        json.dump(d, f, indent=1)


def pour(b, zones, nets):
    """Add copper areas: net, layer, outline, priority, solid."""
    w, h, rad = P.SIZE
    for i, (net, layer, poly, *opt) in enumerate(zones):
        z = pcbnew.ZONE(b)
        z.SetLayer(L[layer])
        z.SetNet(nets[net])
        o = z.Outline()
        o.NewOutline()
        for x, y in poly or [(-w / 2, -h / 2), (w / 2, -h / 2), (w / 2, h / 2), (-w / 2, h / 2)]:
            o.Append(at(x, y))
        z.SetAssignedPriority(opt[0] if opt else 0)
        z.SetLocalClearance(FromMM(.15))
        z.SetMinThickness(FromMM(.15))
        z.SetThermalReliefGap(FromMM(.2))
        z.SetThermalReliefSpokeWidth(FromMM(.3))
        z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL if len(opt) > 1 and opt[1] else pcbnew.ZONE_CONNECTION_THERMAL)
        b.Add(z)


def place():
    project()
    if os.path.exists(FILE):
        os.remove(FILE)
    b = pcbnew.NewBoard(FILE)
    b.SetCopperLayerCount(P.LAYERS)
    nets = {}
    for p in DATA["parts"]:
        for n in p["nets"].values():
            if n and n not in nets:
                nets[n] = pcbnew.NETINFO_ITEM(b, "/" + n)
                b.Add(nets[n])
    for p in DATA["parts"]:
        lib, name = p["fp"].split(":")
        fp = pcbnew.FootprintLoad(os.path.join(SHARE, lib + ".pretty") if os.path.isdir(os.path.join(SHARE, lib + ".pretty")) else os.path.join(HERE, "..", lib + ".pretty"), name)
        assert fp, p["fp"]
        fp.SetFPID(pcbnew.LIB_ID(lib, name))
        fp.SetReference(p["ref"])
        fp.SetValue(p["value"])
        fp.SetPath(pcbnew.KIID_PATH("/" + p["uuid"]))
        for k in ("LCSC", "MPN"):
            fp.SetField(k, p[k.lower()])
            fp.GetField(k).SetVisible(False)
        x, y, rot, side = (*P.PLACE[p["ref"]], "F")[:4] if len(P.PLACE[p["ref"]]) < 4 else P.PLACE[p["ref"]]
        b.Add(fp)
        fp.SetPosition(at(x, y))
        if side == "B":
            fp.Flip(at(x, y), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
        fp.SetOrientationDegrees(rot)
        for pad in fp.Pads():
            n = p["nets"].get(pad.GetNumber())
            if n:
                pad.SetNet(nets[n])
            elif pad.GetNumber() in p["nets"]:
                nc = pcbnew.NETINFO_ITEM(b, "unconnected-(%s-%s-Pad%s)" % (p["ref"], p["names"][pad.GetNumber()].replace("/", "{slash}"), pad.GetNumber()) if not p["names"][pad.GetNumber()] in ("", pad.GetNumber()) else "unconnected-(%s-Pad%s)" % (p["ref"], pad.GetNumber()))
                b.Add(nc)
                pad.SetNet(nc)
        fp.Reference().SetVisible(p["ref"] in P.SHOW)
        fp.Reference().SetTextSize(VECTOR2I(FromMM(.8), FromMM(.8)))
        fp.Reference().SetTextThickness(FromMM(.12))
        fp.Value().SetVisible(False)
        if not p["mpn"] and p["ref"][0] not in "RC":
            fp.SetAttributes(fp.GetAttributes() | pcbnew.FP_EXCLUDE_FROM_POS_FILES | pcbnew.FP_EXCLUDE_FROM_BOM)
    for a, m, c in P.OUTLINE:                        # arcs through three points
        e = pcbnew.PCB_SHAPE(b, pcbnew.SHAPE_T_ARC)
        e.SetArcGeometry(at(*a), at(*m), at(*c))
        e.SetLayer(pcbnew.Edge_Cuts)
        e.SetWidth(FromMM(.05))
        b.Add(e)

    pour(b, P.ZONES, nets)
    for layer, poly in getattr(P, "KEEP", []):       # copper areas that no track may cut through
        z = pcbnew.ZONE(b)
        z.SetIsRuleArea(True)
        if layer == "*":                             # no vias, but tracks may pass on other layers
            z.SetLayerSet(pcbnew.LSET.AllCuMask(P.LAYERS))
        else:
            z.SetLayer(L[layer])
        z.SetDoNotAllowTracks(layer != "*")
        z.SetDoNotAllowVias(layer == "*")
        z.SetDoNotAllowPads(False)
        z.SetDoNotAllowZoneFills(False)
        z.SetDoNotAllowFootprints(False)
        z.Outline().NewOutline()
        for x, y in poly:
            z.Outline().Append(at(x, y))
        b.Add(z)
    for net, x, y, *s in getattr(P, "VIAS", []):
        v = pcbnew.PCB_VIA(b)
        v.SetPosition(at(x, y))
        v.SetNet(nets[net])
        v.SetWidth(FromMM(s[0] if s else .5))
        v.SetDrill(FromMM(s[1] if s else .3))
        b.Add(v)
    for net, layer, width, pts in getattr(P, "TRACKS", []):
        for a, c in zip(pts, pts[1:]):
            t = pcbnew.PCB_TRACK(b)
            t.SetStart(at(*a))
            t.SetEnd(at(*c))
            t.SetWidth(FromMM(width))
            t.SetLayer(L[layer])
            t.SetNet(nets[net])
            b.Add(t)
    for s, x, y, size, layer in P.TEXT:
        t = pcbnew.PCB_TEXT(b)
        t.SetText(s)
        t.SetPosition(at(x, y))
        t.SetTextSize(VECTOR2I(FromMM(size), FromMM(size)))
        t.SetTextThickness(FromMM(max(.1, size * .15)))
        t.SetLayer(pcbnew.F_SilkS if layer == "F" else pcbnew.B_SilkS)
        t.SetMirrored(layer == "B")
        b.Add(t)
    pcbnew.SaveBoard(FILE, b)


def drc():
    subprocess.run([CLI, "pcb", "drc", "--severity-all", "--schematic-parity", "--format", "json", "-o", os.path.join(OUT, "drc.json"), FILE], capture_output=True)
    with open(os.path.join(OUT, "drc.json"), encoding="utf-8") as f:
        d = json.load(f)
    seen, total = {}, 0
    for k in ("violations", "unconnected_items", "schematic_parity"):
        for v in d[k]:
            seen.setdefault((k, v["severity"], v["type"]), []).append(v)
            total += 1
    for k, v in seen.items():
        print(len(v), *k)
        for q in v[:int(os.environ.get("SHOW", 4))]:
            print("     ", "; ".join("%s (%.1f, %.1f)" % (i["description"][:70], i["pos"]["x"] - OX, OY - i["pos"]["y"]) for i in q["items"][:2]))
    b = pcbnew.LoadBoard(FILE)
    for k in P.WHOLE:
        cut = sum(t.GetLength() for t in b.GetTracks() if t.Type() != pcbnew.PCB_VIA_T and t.GetLayer() == L[k])
        print("tracks through whole layer %s: %.0f mm" % (b.GetLayerName(L[k]), pcbnew.ToMM(cut)))
        total += cut > 0
    for z in [z for z in b.Zones() if z.GetIsRuleArea() and z.GetDoNotAllowTracks()]:      # KiCad's own check lets vias in here
        for t in b.GetTracks():
            if t.Type() == pcbnew.PCB_VIA_T and t.GetNetname() != "/GND" and z.Outline().Collide(t.GetPosition(), t.GetWidth(pcbnew.F_Cu) // 2):
                print("via under a screw head: %s (%.1f, %.1f)" % (t.GetNetname(), pcbnew.ToMM(t.GetPosition().x) - OX, OY - pcbnew.ToMM(t.GetPosition().y)))
                total += 1
    print("DRC", "PASS" if not total else "%d findings" % total)
    return total


def picture():
    for s in ("top", "bottom"):
        subprocess.run([CLI, "pcb", "render", "--side", s, "-w", "1400", "--height", "1000", "--zoom", str(getattr(P, "ZOOM", 1)), "-o", os.path.join(OUT, s + ".png"), FILE], capture_output=True)


def route():
    b = pcbnew.LoadBoard(FILE)
    dsn, ses = os.path.join(OUT, "b.dsn"), os.path.join(OUT, "b.ses")
    if os.path.exists(ses):
        os.remove(ses)
    # Outer ground areas get cut up by tracks, so the router must not count on them.
    for z in [z for z in b.Zones() if z.GetNetname() == "/GND" and z.GetLayer() in (pcbnew.F_Cu, pcbnew.B_Cu)]:
        b.Delete(z)
    assert pcbnew.ExportSpecctraDSN(b, dsn)
    # Keep tracks out of the layers that must stay whole.
    with open(dsn, encoding="utf-8") as f:
        text = f.read()
    for k in P.WHOLE:
        text, n = re.subn(r"(\(layer %s\s+\(type )signal" % re.escape(b.GetLayerName(L[k])), r"\1power", text)
        assert n == 1, k
    # The router works with a little more space than the rules ask, so rounding can never break them.
    spare = getattr(P, "SPARE", 0)
    text = re.sub(r"\(clearance ([\d.]+)", lambda m: "(clearance %g" % (float(m[1]) + spare * 1000 if float(m[1]) > 60 else float(m[1])), text)
    with open(dsn, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)
    b = pcbnew.LoadBoard(FILE)
    with open(os.path.join(OUT, "router.log"), "w", encoding="utf-8") as f:
        subprocess.run([ROUTER, "-de", dsn, "-do", ses, "-mp", str(getattr(P, "PASSES", 30)), "-mt", "4", "--usage_and_diagnostic_data.disable_analytics=true", *([] if getattr(P, "POLISH", True) else ["--router.optimizer.enabled=false"])], stdout=f, stderr=f, timeout=getattr(P, "MINUTES", 9) * 60)
    with open(os.path.join(OUT, "router.log"), encoding="utf-8", errors="replace") as f:
        print("".join(q[-160:] for q in f.readlines()[-4:]))
    assert os.path.exists(ses), "no result"
    assert pcbnew.ImportSpecctraSES(b, ses)
    for t in b.GetTracks():                          # the router may use a smaller via than the wire's own; give it the smaller hole too
        if t.Type() != pcbnew.PCB_VIA_T:
            t.SetWidth(max(t.GetWidth(), FromMM(getattr(P, "MIN_TRACK", .1))))
        elif t.GetWidth(pcbnew.F_Cu) - t.GetDrillValue() < FromMM(.2):
            t.SetDrill(t.GetWidth(pcbnew.F_Cu) - FromMM(.2))
    pcbnew.SaveBoard(FILE, b)


def stitch(b, grid=2.2, net="/GND"):
    """Tie the ground areas on all layers together wherever a via fits."""
    r, gap = .25, .17
    things, holes, bores = [], [], []
    for t in b.GetTracks():
        if t.Type() == pcbnew.PCB_VIA_T:
            holes.append(t.GetPosition())
        if t.GetNetname() != net:
            things.append(t.GetEffectiveShape())
    for p in b.GetPads():
        things.append(p.GetEffectiveShape(p.GetLayer() if p.GetAttribute() == pcbnew.PAD_ATTRIB_SMD else pcbnew.F_Cu))
        if p.GetDrillSizeX():
            holes.append(p.GetPosition())
            if p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
                things.append(p.GetEffectiveHoleShape())
                bores.append((p.GetPosition(), p.GetDrillSizeX() / 2 + FromMM(r + .25)))
    own = [z for z in b.Zones() if z.GetNetname() == net]
    other = [z for z in b.Zones() if z.GetNetname() != net and z.GetLayer() in (pcbnew.F_Cu, pcbnew.B_Cu)]
    other += [z for f in b.GetFootprints() for z in f.Zones() if z.GetIsRuleArea() and z.GetDoNotAllowVias()]
    other += [z for z in b.Zones() if z.GetIsRuleArea() and (z.GetDoNotAllowVias() or z.GetZoneName() == "link")]
    n = b.FindNet(net)
    w, h, rad = P.SIZE
    outer = [z for z in own if z.GetLayer() in (pcbnew.F_Cu, pcbnew.B_Cu)]

    def fits(x, y):
        if not P.inside(x, y, .6):
            return False
        p = at(x, y)
        return not (any((p - q).EuclideanNorm() < FromMM(.75) for q in holes) or any((p - q).EuclideanNorm() < d for q, d in bores) or any(s.Collide(p, FromMM(r + gap)) for s in things)
                    or any(z.Outline().Collide(p, FromMM(r + gap)) for z in other))

    def drop(x, y):
        v = pcbnew.PCB_VIA(b)
        v.SetPosition(at(x, y))
        v.SetNet(n)
        v.SetWidth(FromMM(2 * r))
        v.SetDrill(FromMM(.3))
        b.Add(v)
        holes.append(at(x, y))
    count = 0
    for i in range(int(w / grid)):
        for j in range(int(h / grid)):
            x, y = -w / 2 + grid * (i + .5), -h / 2 + grid * (j + .5)
            if fits(x, y) and any(z.HitTestFilledArea(z.GetLayer(), at(x, y), 0) for z in outer):
                drop(x, y)
                count += 1
    # Every separate patch of ground needs at least one via of its own.
    for z in outer:
        fill = z.GetFilledPolysList(z.GetLayer())
        for k in range(fill.OutlineCount()):
            o = fill.Outline(k)
            if any(o.PointInside(q) for q in holes):
                continue
            bb = o.BBox()
            x0, y0 = pcbnew.ToMM(bb.GetLeft()) - OX, OY - pcbnew.ToMM(bb.GetBottom())
            pts = [(x0 + .15 * i, y0 + .15 * j) for i in range(int(pcbnew.ToMM(bb.GetWidth()) / .15) + 1) for j in range(int(pcbnew.ToMM(bb.GetHeight()) / .15) + 1)]
            spot = next((q for q in pts if o.PointInside(at(*q)) and fits(*q)), None)
            if spot:
                drop(*spot)
                count += 1
    print("added", count, "ground vias")


def extra_vias(b, want, r=.2, hole=.2):
    """Adds vias to a wide copper area wherever they fit between what is already there."""
    things = list(b.GetTracks()) + list(b.GetPads())
    n = 0
    for net, x, y in want:
        p, ok = at(x, y), True
        name = "/" + net
        for t in things:
            near = t.GetBoundingBox()
            near.Inflate(FromMM(.8))
            if not near.Contains(p):
                continue
            hole2 = t.GetDrillSizeX() if t.Type() == pcbnew.PCB_PAD_T else t.GetDrillValue() if t.Type() == pcbnew.PCB_VIA_T else 0
            if hole2 and (t.GetPosition() - p).EuclideanNorm() < hole2 / 2 + FromMM(hole / 2 + .26):
                ok = False
            if t.GetNetname() != name:
                for k in L.values():
                    if t.IsOnLayer(k) and t.GetEffectiveShape(k).Collide(p, FromMM(r) + max(FromMM(.105), t.GetOwnClearance(k))):
                        ok = False
        if ok:
            v = pcbnew.PCB_VIA(b)
            v.SetPosition(p), v.SetWidth(FromMM(2 * r)), v.SetDrill(FromMM(hole)), v.SetNet(b.FindNet(name))
            b.Add(v)
            things.append(v)
            n += 1
    print("added %d of %d extra power vias" % (n, len(want)))


def finish():
    b = pcbnew.LoadBoard(FILE)
    late = getattr(P, "LATE", [])
    if late and not any(z.GetZoneName() == "late" for z in b.Zones()):
        old = {z.m_Uuid.AsString() for z in b.Zones()}
        pour(b, late, {q[0]: b.FindNet("/" + q[0]) for q in late})
        for z in b.Zones():
            if z.m_Uuid.AsString() not in old:
                z.SetZoneName("late")
    if not any(z.GetZoneName() == "link" for z in b.Zones()):
        pads = {"%s.%s" % (p.GetParentFootprint().GetReference(), p.GetNumber()): p for p in b.GetPads()}
        for one, two in getattr(P, "LINKS", []):     # joins two pads directly, and keeps the first one out of the copper around it
            p, q = pads[one], pads[two]
            z = pcbnew.ZONE(b)
            z.SetIsRuleArea(True)
            z.SetZoneName("link")
            z.SetLayer(p.GetLayer())
            z.SetDoNotAllowTracks(False), z.SetDoNotAllowPads(False), z.SetDoNotAllowFootprints(False)
            z.SetDoNotAllowVias(False), z.SetDoNotAllowZoneFills(True)
            for t in list(b.GetTracks()):            # its own via or track to the same net would be a second path
                if t.GetNetname() == p.GetNetname() and (t.HitTest(p.GetPosition()) or t.GetEffectiveShape().Collide(p.GetEffectiveShape(p.GetLayer()), 0)):
                    b.Delete(t)
            z.Outline().NewOutline()
            c = p.GetPosition()
            for a in range(0, 360, 30):
                z.Outline().Append(pcbnew.VECTOR2I(int(c.x + FromMM(.45) * math.cos(math.radians(a))), int(c.y + FromMM(.45) * math.sin(math.radians(a)))))
            b.Add(z)
            t = pcbnew.PCB_TRACK(b)
            t.SetStart(c), t.SetEnd(q.GetPosition())
            t.SetLayer(p.GetLayer()), t.SetNet(p.GetNet()), t.SetWidth(FromMM(.25))
            b.Add(t)
    if getattr(P, "MORE", []):
        extra_vias(b, P.MORE)
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    b.BuildConnectivity()
    while True:                                      # trim leftover ends of tracks that lead nowhere
        loose = [t for t in b.GetTracks() if t.GetNetname() not in ("/GND", "/VBUS") and b.GetConnectivity().TestTrackEndpointDangling(t, False)]
        if not loose:
            break
        for t in loose:
            print("trimmed", t.GetNetname(), "via" if t.Type() == pcbnew.PCB_VIA_T else "%.2f mm" % pcbnew.ToMM(t.GetLength()))
            b.Delete(t)
        b.BuildConnectivity()
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    stitch(b)
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    pcbnew.SaveBoard(FILE, b)
    return drc()


def bodies(file):
    """Swaps in a similar 3D body where KiCad has none for the footprint. Lists the parts still without one."""
    b, none = pcbnew.LoadBoard(file), []
    for fp in b.GetFootprints():
        old = [(m.m_Filename, m.m_Offset, m.m_Rotation, m.m_Scale) for m in fp.Models()]
        if any(os.path.basename(q[0]) in MODELS for q in old):
            new = []
            for name, offset, turn, scale in old:
                m = pcbnew.FP_3DMODEL()
                m.m_Filename, m.m_Offset, m.m_Rotation, m.m_Scale = MODELS.get(os.path.basename(name), name), offset, turn, scale
                new.append(m)
            fp.Models().clear()
            for m in new:
                fp.Add3DModel(m)
        if not any(os.path.exists(re.sub(r"\$\{[^}]+\}", lambda _: LIB3D, m.m_Filename)) for m in fp.Models()):
            none.append(fp.GetReference())
    pcbnew.SaveBoard(file, b)
    with open(os.path.join(OUT, "no_body.json"), "w") as f:
        json.dump(sorted(none), f)
    print("no 3D body:", " ".join(sorted(none)))


def step():
    bodies(FILE)
    subprocess.run([CLI, "pcb", "export", "step", "--subst-models", "--force", "--user-origin", "%gx%gmm" % (OX, OY), "-o", os.path.join(OUT, NAME + ".step"), FILE], check=True, capture_output=True)


def export():
    fab = os.path.join(DIR, "factory")
    shutil.rmtree(fab, ignore_errors=True)
    os.makedirs(fab)
    g = os.path.join(OUT, "gerber")
    shutil.rmtree(g, ignore_errors=True)
    os.makedirs(g)
    inner = ",".join("In%d.Cu" % i for i in range(1, P.LAYERS - 1))
    subprocess.run([CLI, "pcb", "export", "gerbers", "-o", g, "-l", "F.Cu,%s,B.Cu,F.Paste,B.Paste,F.Silkscreen,B.Silkscreen,F.Mask,B.Mask,Edge.Cuts" % inner, "--subtract-soldermask", FILE], check=True, capture_output=True)
    subprocess.run([CLI, "pcb", "export", "drill", "-o", g + os.sep, "--excellon-separate-th", FILE], check=True, capture_output=True)
    with zipfile.ZipFile(os.path.join(fab, NAME + "-gerbers.zip"), "w", zipfile.ZIP_DEFLATED) as z:
        for q in glob.glob(os.path.join(g, "*")):
            z.write(q, os.path.basename(q))
    fitted = [p for p in DATA["parts"] if not p["fp"].startswith(("MountingHole:", "TestPoint:", "NetTie:", "Jumper:"))]      # the rest is only copper or holes
    rows = {}
    for p in fitted:
        rows.setdefault((p["value"], p["fp"].split(":")[1], p["mpn"]), []).append(p["ref"])
    with open(os.path.join(fab, NAME + "-parts-list.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Comment", "Designator", "Footprint", "Maker's number", "Quantity"])
        for (v, fp, m), r in rows.items():
            w.writerow([v, ",".join(r), fp, m, len(r)])
    b = pcbnew.LoadBoard(FILE)
    have = {p["ref"] for p in fitted}
    with open(os.path.join(fab, NAME + "-positions.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
        for q in b.GetFootprints():
            if q.GetReference() in have:
                w.writerow([q.GetReference(), "%.3fmm" % (pcbnew.ToMM(q.GetPosition().x) - OX), "%.3fmm" % (OY - pcbnew.ToMM(q.GetPosition().y)), "Bottom" if q.IsFlipped() else "Top", "%.0f" % (q.GetOrientationDegrees() % 360)])
    step()
    shutil.copy(os.path.join(OUT, NAME + "-schematic.pdf"), fab)
    print("exported", sorted(os.listdir(fab)))


if __name__ == "__main__":
    if len(sys.argv) < 3:
        sys.exit("Say which steps to do: place route finish drc picture export (place and route start the layout again from nothing)")
    for job in sys.argv[2:]:
        {"place": place, "route": route, "finish": finish, "drc": drc, "picture": picture, "export": export, "step": step}[job]()
