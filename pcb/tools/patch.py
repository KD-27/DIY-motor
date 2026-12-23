"""Finishes the last few connections the router could not find, on a fine 0.05 mm grid.

    python pcb/tools/patch.py driver        (ordinary Python; it calls KiCad's own for reading and writing the board)

    python pcb/tools/patch.py driver PC_2 -2.36 11.61 -2.15 12.65      joins two points of one wire (mm from the centre).
                                                                      Several groups of five may follow each other

It reads the open connections from the last design rules check, so run `layout.py <board> drc` before and after.
It never moves anything that is already there. With NETS=GHA,GLA it joins only those, in that order. WIDTH=.25 makes wider tracks. LOCK=1 fixes them in place.
With THROUGH=1 a via may pass through the wide power copper on top.
Adapted from DIY Drone (KD-27/diy-drone) for a round board with three signal layers.
"""
import heapq
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
KICAD = r"C:\Program Files\KiCad\10.0\bin\python.exe"
TRACK, GAP, VIA, HOLE = float(os.environ.get("WIDTH", .15)), .13, .45, .25           # mm


def dump(folder):
    """In KiCad's Python: every copper shape, grown by the space a new track or via needs."""
    import pcbnew
    from pcbnew import FromMM, ToMM
    b = pcbnew.LoadBoard(os.path.join(folder, os.path.basename(folder) + ".kicad_pcb"))
    layers = [k for k in (pcbnew.F_Cu, pcbnew.In2_Cu, pcbnew.B_Cu)]
    out = {"track": [], "via": [], "own": [], "holes": []}

    def add(kind, item, grow, n, net):
        p = pcbnew.SHAPE_POLY_SET()
        item.TransformShapeToPolygon(p, layers[n], FromMM(max(grow, 0)), FromMM(.005), pcbnew.ERROR_OUTSIDE)
        for i in range(p.OutlineCount()):
            o = p.Outline(i)
            out[kind].append((n, net, [(ToMM(o.CPoint(j).x), ToMM(o.CPoint(j).y)) for j in range(o.PointCount())]))
    for it in list(b.GetTracks()) + list(b.GetPads()):
        pad = it.Type() == pcbnew.PCB_PAD_T
        for n, k in enumerate(layers):
            if it.IsOnLayer(k):
                if pad and it.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
                    continue
                gap = max(GAP, ToMM(it.GetOwnClearance(k)) + .002)
                for kind, g in (("track", gap + TRACK / 2), ("via", gap + VIA / 2), ("own", 0)):
                    add(kind, it, g, n, it.GetNetname())
        d = it.GetDrillSizeX() if pad else it.GetDrillValue() if it.Type() == pcbnew.PCB_VIA_T else 0
        if d:
            out["holes"].append((ToMM(it.GetPosition().x), ToMM(it.GetPosition().y), ToMM(d) / 2))
    out["areas"] = [(layers.index(z.GetLayer()), z.GetNetname(), [(ToMM(z.Outline().Outline(0).CPoint(j).x), ToMM(z.Outline().Outline(0).CPoint(j).y)) for j in range(z.Outline().Outline(0).PointCount())])
                    for z in b.Zones() if not z.GetIsRuleArea() and z.GetLayer() in layers and z.GetAssignedPriority() > 0]
    for z in b.Zones():                          # keep-out areas block every net
        if z.GetIsRuleArea():
            o = z.Outline().Outline(0)
            pts = [(ToMM(o.CPoint(j).x), ToMM(o.CPoint(j).y)) for j in range(o.PointCount())]
            for n, k in enumerate(layers):
                if z.IsOnLayer(k):
                    out["track"] += [(n, "*", pts)] if z.GetDoNotAllowTracks() else []
                    out["via"] += [(n, "*", pts)]     # tracks are kept out from under screw heads, so vias are too
    p = pcbnew.SHAPE_POLY_SET()
    assert b.GetBoardPolygonOutlines(p, True)
    o = p.Outline(0)
    out["outline"] = [(ToMM(o.CPoint(j).x), ToMM(o.CPoint(j).y)) for j in range(o.PointCount())]
    r = b.GetBoardEdgesBoundingBox()
    out["box"] = [ToMM(r.GetX()), ToMM(r.GetY()), ToMM(r.GetRight()), ToMM(r.GetBottom())]
    with open(os.path.join(folder, "out", "patch_in.json"), "w") as f:
        json.dump(out, f)


def write(folder):
    import pcbnew
    from pcbnew import FromMM, VECTOR2I
    name = os.path.join(folder, os.path.basename(folder) + ".kicad_pcb")
    b = pcbnew.LoadBoard(name)
    layers = [pcbnew.F_Cu, pcbnew.In2_Cu, pcbnew.B_Cu]
    with open(os.path.join(folder, "out", "patch_out.json")) as f:
        for net, tracks, vias in json.load(f):
            n = b.FindNet(net)
            for k, a, c in tracks:
                t = pcbnew.PCB_TRACK(b)
                t.SetStart(VECTOR2I(FromMM(a[0]), FromMM(a[1]))), t.SetEnd(VECTOR2I(FromMM(c[0]), FromMM(c[1])))
                t.SetLayer(layers[k]), t.SetWidth(FromMM(TRACK)), t.SetNet(n), t.SetLocked(bool(os.environ.get("LOCK")))
                b.Add(t)
            for x, y in vias:
                v = pcbnew.PCB_VIA(b)
                v.SetPosition(VECTOR2I(FromMM(x), FromMM(y))), v.SetWidth(FromMM(VIA)), v.SetDrill(FromMM(HOLE)), v.SetNet(n), v.SetLocked(bool(os.environ.get("LOCK")))
                b.Add(v)
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    pcbnew.SaveBoard(name, b)


def search():
    """The shortest way over the grid, compiled so that it takes a second instead of minutes."""
    import numba
    import numpy as np

    @numba.njit(cache=True)
    def go(bad, nov, own, start, goal, via):
        L, H, W = bad.shape
        dist, back = np.full(L * H * W, np.float32(1e9)), np.full(L * H * W, -1, np.int32)
        heap = [(np.float32(0), 0)]
        heap.pop()
        for k in np.flatnonzero(start.ravel()):
            dist[k] = 0
            heap.append((np.float32(0), k))
        while heap:
            g, k = heapq.heappop(heap)
            if g > dist[k]:
                continue
            n, y, x = k // (H * W), k // W % H, k % W
            if goal[n, y, x]:
                return k, back
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    if (dy or dx) and 0 <= y + dy < H and 0 <= x + dx < W and not bad[n, y + dy, x + dx]:
                        t = (n * H + y + dy) * W + x + dx
                        c = np.float32(g + (1.4142 if dy and dx else 1.) * (.05 if own[n, y, x] and own[n, y + dy, x + dx] else 1.))
                        if c < dist[t]:
                            dist[t], back[t] = c, k
                            heapq.heappush(heap, (c, t))
            on = own[:, y, x].all()
            if on or not nov[y, x]:
                for m in range(L):
                    t = (m * H + y) * W + x
                    c = np.float32(g + (0 if on else via))
                    if m != n and not bad[m, y, x] and c < dist[t]:
                        dist[t], back[t] = c, k
                        heapq.heappush(heap, (c, t))
        return -1, back
    return go


def solve(folder, joins=()):
    import cv2
    import numpy as np
    from scipy import ndimage
    go = search()
    with open(os.path.join(folder, "out", "patch_in.json")) as f:
        D = json.load(f)
    with open(os.path.join(folder, "out", "drc.json"), encoding="utf-8") as f:
        todo = json.load(f)["unconnected_items"]
    if os.environ.get("NETS"):
        want = ["/" + n for n in os.environ["NETS"].split(",")]
        name = lambda u: u["items"][0]["description"].split("[")[1].split("]")[0]
        todo = sorted((u for u in todo if name(u) in want), key=lambda u: want.index(name(u)))
    if joins:
        todo = []
    for net, ax, ay, bx, by in joins[::-1]:
        todo.insert(0, {"items": [{"description": "Point [/%s]" % net, "pos": {"x": 100 + float(x), "y": 100 - float(y)}} for x, y in ((ax, ay), (bx, by))]})
    S = .05
    x0, y0, x1, y1 = D["box"]
    W, H = int((x1 - x0) / S) + 1, int((y1 - y0) / S) + 1
    q = lambda pts: np.round((np.array(pts) - (x0, y0)) / S * 16).astype(np.int32)

    def paint(shapes, keep):
        m = np.zeros((3, H, W), np.uint8)
        for n, net, p in shapes:
            if keep(net):
                cv2.fillPoly(m[n], [q(p)], 1, cv2.LINE_8, 4)
        return m.astype(bool)
    board = np.zeros((H, W), np.uint8)
    cv2.fillPoly(board, [q(D["outline"])], 1, cv2.LINE_8, 4)
    k = 2 * (int((.3 + VIA / 2) / S) + 1) + 1    # copper keeps 0.3 mm from the board's edge
    edge = cv2.erode(cv2.copyMakeBorder(board, k, k, k, k, cv2.BORDER_CONSTANT), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))[k:-k, k:-k] == 0
    done, left = [], []
    for u in todo:
        a, c = u["items"][:2]
        net = a["description"].split("[")[1].split("]")[0]
        bad, badv, own = paint(D["track"], lambda n: n != net), paint(D["via"], lambda n: n != net), paint(D["own"], lambda n: n == net)
        area = paint(D["areas"], lambda n: n != net)
        wide = np.ones((9, 9), np.uint8)         # keep 0.2 mm from the edge of power areas
        bad |= np.array([cv2.dilate(q_.astype(np.uint8), wide) for q_ in area]).astype(bool) | edge
        noV = badv.any(0) | edge
        if not os.environ.get("THROUGH"):       # no holes in the wide power copper on top
            noV |= paint([s for s in D["areas"] if s[0] == 0], lambda n: n != net)[0]
        for hx, hy, r in D["holes"]:
            cv2.circle(h := noV.astype(np.uint8), (round((hx - x0) / S), round((hy - y0) / S)), int(np.ceil((r + HOLE / 2 + .25) / S)), 1, -1)
            noV = h.astype(bool)
        for hx, hy, r in D["holes"]:
            h = np.zeros((H, W), np.uint8)
            cv2.circle(h, (round((hx - x0) / S), round((hy - y0) / S)), int(np.ceil((r + .205 + TRACK / 2) / S)), 1, -1)
            bad |= h.astype(bool)
        bad &= ~own

        if not os.environ.get("PADS"):          # PADS=1: end on a pad or track, not at the edge of a power area
            own |= paint(D["areas"], lambda n: n == net)
        # Pieces already joined to each other count as one, so the new track may start or end anywhere on them
        lab, top = np.zeros(own.shape, np.int32), 0
        for n in range(3):
            q_, k_ = ndimage.label(own[n], np.ones((3, 3)))
            lab[n] = np.where(q_ > 0, q_ + top, 0)
            top += k_
        same = list(range(top + 1))

        def root(i):
            while same[i] != i:
                i = same[i]
            return i
        for hx, hy, _ in D["holes"]:
            j, i = round((hy - y0) / S), round((hx - x0) / S)
            on = [int(v) for v in lab[:, j, i] if v]
            if len(on) == 3:
                for v in on[1:]:
                    same[root(v)] = root(on[0])
        lab = np.array([root(i) for i in range(top + 1)])[lab]

        def piece(i):
            j, k = round((i["pos"]["y"] - y0) / S), round((i["pos"]["x"] - x0) / S)
            on = [n for n, t in enumerate(("F.Cu", "In2.Cu", "B.Cu")) if t in i["description"]][:1] or range(3)
            best = None                     # the nearest copper of this net
            for n in on:
                ys, xs = np.nonzero(lab[n])
                if len(ys):
                    d = (ys - j) ** 2 + (xs - k) ** 2
                    m = np.argmin(d)
                    best = min(best or (1e9, 0), (d[m], lab[n, ys[m], xs[m]]))
            return lab == best[1]
        start, goal = piece(a), piece(c)
        if (start & goal).any():
            print("already joined ", net)
            continue
        end, back = go(bad, noV, own, start, goal, 25.)
        what = "%s  %s -> %s" % (net, a["description"][:28], c["description"][:28])
        if end < 0:
            left.append(what)
            continue
        path = [end]
        while back[path[-1]] >= 0:
            path.append(int(back[path[-1]]))
        path = [(k // (H * W), k // W % H, k % W) for k in path]
        at = lambda s: (round(x0 + s[2] * S, 4), round(y0 + s[1] * S, 4))
        tracks, vias = [], []
        i = 0
        while i < len(path) - 1:
            s, t = path[i], path[i + 1]
            if s[0] != t[0]:
                if not own[:, s[1], s[2]].all():
                    vias.append(at(s))
                i += 1
                continue
            step = (t[1] - s[1], t[2] - s[2])
            j = i + 1
            while j + 1 < len(path) and path[j + 1][0] == s[0] and (path[j + 1][1] - path[j][1], path[j + 1][2] - path[j][2]) == step:
                j += 1
            if not all(own[p] for p in path[i:j + 1]):
                tracks.append((s[0], at(s), at(path[j])))
            i = j
        done.append((net, tracks, vias))
        for k, p, r in tracks:             # later connections must keep clear of this one
            for kind, g in (("track", GAP + TRACK), ("via", GAP + TRACK / 2 + VIA / 2), ("own", TRACK / 2)):
                p_, r_ = np.array(p), np.array(r)
                e = (r_ - p_) / max(np.linalg.norm(r_ - p_), 1e-9)
                o = np.array([-e[1], e[0]])
                D[kind].append((k, net, [tuple(p_ - e * g + o * g), tuple(r_ + e * g + o * g), tuple(r_ + e * g - o * g), tuple(p_ - e * g - o * g)]))
        for x, y in vias:
            for kind, g in (("track", VIA / 2 + GAP + TRACK / 2), ("via", VIA + GAP), ("own", VIA / 2)):
                D[kind] += [(k, net, [(x + g * np.cos(w) * 1.03, y + g * np.sin(w) * 1.03) for w in np.arange(0, 2 * np.pi, .4)]) for k in range(3)]
            D["holes"].append((x, y, HOLE / 2))
        print("found  ", what, "%d pieces, %d vias" % (len(tracks), len(vias)))
    for w in left:
        print("NO WAY ", w)
    with open(os.path.join(folder, "out", "patch_out.json"), "w") as f:
        json.dump(done, f)


if __name__ == "__main__":
    folder = os.path.abspath(sys.argv[1]) if os.path.isdir(sys.argv[1]) else os.path.join(HERE, "..", sys.argv[1])
    folder = os.path.normpath(folder)
    if len(sys.argv) == 3:
        {"dump": dump, "write": write}[sys.argv[2]](folder)
    else:
        subprocess.run([KICAD, os.path.abspath(__file__), folder, "dump"], check=True)
        solve(folder, [sys.argv[i:i + 5] for i in range(2, len(sys.argv), 5)])
        subprocess.run([KICAD, os.path.abspath(__file__), folder, "write"], check=True)
