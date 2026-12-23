"""Routes a whole board by negotiation, on a 0.05 mm grid.

    python pcb/tools/router.py driver        (Python with numpy, scipy, opencv and numba; it calls KiCad's own for the board)

Every connection first takes its shortest way, even across others. Places wanted by several nets then get more expensive
each round, and the nets in the way move, until none overlap. (The method is known as PathFinder.)
Start from a placed board: run `layout.py driver place` first and `layout.py driver finish` after.
With WARM=1 it starts from its last result (out/router_out.json) and moves only what it has to. AGAIN=3V3,INHA redoes those.
Copper that is already there stays. Nets with a whole layer of their own only need a via down to it.
"""
import heapq
import json
import math
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
KICAD = r"C:\Program Files\KiCad\10.0\bin\python.exe"
S = .05                                                   # grid, mm
GAP, VIA, HOLE, EDGE = .135, .45, .25, .3                 # mm
WIDTH = (.15, .25)                                        # signals; gates and supplies
ROUNDS = 200
NOW_MAX, MEMORY = float(os.environ.get("NOW", 9)), float(os.environ.get("MEMORY", 2))      # price of an overlap now, and of one that keeps coming back


def dump(folder):
    import pcbnew
    from pcbnew import FromMM, ToMM
    sys.path.insert(0, folder)
    import placement as P
    b = pcbnew.LoadBoard(os.path.join(folder, os.path.basename(folder) + ".kicad_pcb"))
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    layers = [pcbnew.F_Cu, pcbnew.In2_Cu, pcbnew.B_Cu]
    pts = lambda o: [(ToMM(o.CPoint(j).x), ToMM(o.CPoint(j).y)) for j in range(o.PointCount())]
    out = dict(own=[], thin=[], wide=[], via=[], holes=[], bare=[], areas=[], keep=[], wide_nets=[], plane=sorted({"/" + z[0] for z in P.ZONES if z[1] in P.WHOLE}))
    grow = dict(own=0, thin=GAP + WIDTH[0] / 2, wide=GAP + WIDTH[1] / 2, via=GAP + VIA / 2)

    def add(it, net, kinds):
        for n, k in enumerate(layers):
            if it.IsOnLayer(k):
                for kind in kinds:
                    p = pcbnew.SHAPE_POLY_SET()
                    it.TransformShapeToPolygon(p, k, FromMM(grow[kind]), FromMM(.005), pcbnew.ERROR_OUTSIDE)
                    out[kind] += [(n, net, pts(p.Outline(i))) for i in range(p.OutlineCount())]
    for it in list(b.GetTracks()) + list(b.GetPads()):
        pad = it.Type() == pcbnew.PCB_PAD_T
        d = it.GetDrillSizeX() if pad else it.GetDrillValue() if it.Type() == pcbnew.PCB_VIA_T else 0
        if d:
            bare = pad and it.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH
            out["bare" if bare else "holes"].append((ToMM(it.GetPosition().x), ToMM(it.GetPosition().y), ToMM(d) / 2))
            if bare:
                continue
        add(it, it.GetNetname() or "?%d" % len(out["own"]), ("own", "thin", "wide", "via"))
    for fp in b.GetFootprints():
        for g in fp.GraphicalItems():
            if any(g.IsOnLayer(k) for k in layers):        # the joint in a sense line: keep off it
                add(g, "*", ("thin", "wide", "via"))
    for z in b.Zones():
        for n, k in enumerate(layers):
            if z.IsOnLayer(k):
                p = pts(z.Outline().Outline(0))
                if z.GetIsRuleArea():
                    out["keep"].append((n, "*", p))
                elif z.GetAssignedPriority() > 0:
                    out["areas"].append((n, z.GetNetname(), p))
    for c, q in P.CLASSES.items():
        if c != "Default":
            out["wide_nets"] += q[4]
    p = pcbnew.SHAPE_POLY_SET()
    assert b.GetBoardPolygonOutlines(p, True)
    out["outline"] = pts(p.Outline(0))
    r = b.GetBoardEdgesBoundingBox()
    out["box"] = [ToMM(r.GetX()), ToMM(r.GetY()), ToMM(r.GetRight()), ToMM(r.GetBottom())]
    with open(os.path.join(folder, "out", "router_in.json"), "w") as f:
        json.dump(out, f)


def write(folder):
    import pcbnew
    from pcbnew import FromMM, VECTOR2I
    name = os.path.join(folder, os.path.basename(folder) + ".kicad_pcb")
    b = pcbnew.LoadBoard(name)
    layers = [pcbnew.F_Cu, pcbnew.In2_Cu, pcbnew.B_Cu]
    with open(os.path.join(folder, "out", "router_out.json")) as f:
        for net, width, tracks, vias in json.load(f):
            n = b.FindNet(net)
            for k, a, c in tracks:
                t = pcbnew.PCB_TRACK(b)
                t.SetStart(VECTOR2I(FromMM(a[0]), FromMM(a[1]))), t.SetEnd(VECTOR2I(FromMM(c[0]), FromMM(c[1])))
                t.SetLayer(layers[k]), t.SetWidth(FromMM(width)), t.SetNet(n)
                b.Add(t)
            for x, y in vias:
                v = pcbnew.PCB_VIA(b)
                v.SetPosition(VECTOR2I(FromMM(x), FromMM(y))), v.SetWidth(FromMM(VIA)), v.SetDrill(FromMM(HOLE)), v.SetNet(n)
                b.Add(v)
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    pcbnew.SaveBoard(name, b)


def compiled():
    import numba
    import numpy as np

    @numba.njit(cache=True)
    def go(owner, owner_v, occ, occ_v, hist, hist_v, extra_t, extra_v, net, starts, goal, to_plane, pres, box, via):
        """Cheapest way from the start cells to a goal cell (or, for a net with its own layer, to any free via spot)."""
        L, H, W = owner.shape
        dist, back = np.full(L * H * W, np.float32(1e9)), np.full(L * H * W, -1, np.int32)
        y0, y1, x0, x1 = box
        heap = [(np.float32(0), np.float32(0), 0)]
        heap.pop()

        def far(y, x):
            if to_plane:
                return 0.
            dy, dx = max(y0 - y, 0, y - y1), max(x0 - x, 0, x - x1)
            return max(dy, dx) + .4142 * min(dy, dx)
        for k in starts:
            n, y, x = k // (H * W), k // W % H, k % W
            if owner[n, y, x] == 0 or owner[n, y, x] == net:
                dist[k] = 0
                heapq.heappush(heap, (np.float32(far(y, x)), np.float32(0), k))
        while heap:
            _, g, k = heapq.heappop(heap)
            if k < 0:
                return -k - 1, True, back
            if g > dist[k]:
                continue
            n, y, x = k // (H * W), k // W % H, k % W
            if goal[n, y, x]:
                return k, False, back
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    v, u = y + dy, x + dx
                    if (dy or dx) and 0 <= v < H and 0 <= u < W and (owner[n, v, u] == 0 or owner[n, v, u] == net):
                        t = (n * H + v) * W + u
                        c = np.float32(g + (1.4142 if dy and dx else 1.) * (1. + extra_t[n, v, u] + hist[n, v, u] + pres * occ[n, v, u]))
                        if c < dist[t]:
                            dist[t], back[t] = c, k
                            heapq.heappush(heap, (np.float32(c + far(v, u)), c, t))
            if owner_v[y, x] == 0 or owner_v[y, x] == net:
                c = np.float32(g + via * (1. + hist_v[y, x] + pres * occ_v[y, x]) + extra_v[y, x])
                if to_plane:
                    heapq.heappush(heap, (c, c, -k - 1))
                for m in range(L):
                    t = (m * H + y) * W + x
                    if m != n and (owner[m, y, x] == 0 or owner[m, y, x] == net) and c < dist[t]:
                        dist[t], back[t] = c, k
                        heapq.heappush(heap, (np.float32(c + far(y, x)), c, t))
        return -1, False, back
    return go


def solve(folder):
    import cv2
    import numpy as np
    from fnmatch import fnmatch
    from scipy import ndimage
    go = compiled()
    with open(os.path.join(folder, "out", "router_in.json")) as f:
        D = json.load(f)
    x0, y0, x1, y1 = D["box"]
    W, H = int((x1 - x0) / S) + 1, int((y1 - y0) / S) + 1
    q = lambda p: np.round((np.array(p) - (x0, y0)) / S * 16).astype(np.int32)
    ell = lambda r: cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))

    def paint(shapes, one=False):
        m = np.zeros((3, H, W), np.uint8)
        for n, _, p in shapes:
            cv2.fillPoly(m[n], [q(p)], 1, cv2.LINE_8, 4)
        return m.any(0) if one else m.astype(bool)
    names = sorted({s[1] for s in D["own"]})
    num = {k: i + 1 for i, k in enumerate(names)}
    by = lambda kind, net: [s for s in D[kind] if s[1] == net]

    # Whose fixed copper keeps others out of each cell: 0 nobody's, a net's number, or -1 everyone kept out
    def own_map(maps, m, i):
        maps[m & (maps != 0) & (maps != i)] = -1
        maps[m & (maps == 0)] = i
    board = np.zeros((H, W), np.uint8)
    cv2.fillPoly(board, [q(D["outline"])], 1, cv2.LINE_8, 4)

    def off(r):
        k = int(r / S) + 2
        return cv2.erode(cv2.copyMakeBorder(board, k, k, k, k, cv2.BORDER_CONSTANT), ell(k))[k:-k, k:-k] == 0
    owner, owner_v = np.zeros((2, 3, H, W), np.int16), np.zeros((H, W), np.int16)
    for c, kind in enumerate(("thin", "wide")):
        for k in names:
            own_map(owner[c], paint(by(kind, k)), num[k])
        owner[c][paint(by(kind, "*")) & ~paint(D["own"])] = -1
        blocked = paint(D["keep"]) | off(EDGE + WIDTH[c] / 2)
        owner[c][blocked] = -1
    for k in names:
        own_map(owner_v, paint(by("via", k), True), num[k])
    owner_v[off(EDGE + VIA / 2) | paint(D["keep"] + by("via", "*"), True)] = -1
    holes = np.zeros((H, W), np.uint8)
    for hx, hy, r in D["holes"] + D["bare"]:
        cv2.circle(holes, (round((hx - x0) / S), round((hy - y0) / S)), math.ceil((r + HOLE / 2 + .25) / S), 1, -1)
    owner_v[holes > 0] = -1
    extra_t = np.array([cv2.dilate(m.astype(np.uint8), ell(6)) for m in paint(D["areas"])]).astype(np.float32) * 5      # tracks may cut into power areas, but only if they must
    extra_t[1] += .4                                      # and the middle layer is better left whole: it carries 3.3 V
    extra_v = np.where(paint(D["areas"], True), 40, 0).astype(np.float32)      # vias rather not through power areas

    # The separate pieces of copper of each net
    jobs = []
    for k in names:
        if k[0] == "?" or "unconnected" in k:
            continue
        own = paint(by("own", k)) | paint(by("areas", k))
        lab, top = np.zeros(own.shape, np.int32), 0
        for n in range(3):
            m, c = ndimage.label(own[n], np.ones((3, 3)))
            lab[n] = np.where(m > 0, m + top, 0)
            top += c
        same = list(range(top + 1))

        def root(i):
            while same[i] != i:
                i = same[i]
            return i
        deep = set()
        for hx, hy, _ in D["holes"]:
            on = [int(v) for v in lab[:, round((hy - y0) / S), round((hx - x0) / S)] if v]
            if len(on) == 3:
                deep.add(on[0])
                for v in on[1:]:
                    same[root(v)] = root(on[0])
        deep = {root(i) for i in deep}
        lab = np.array([root(i) for i in range(top + 1)])[lab].ravel()
        parts = {i: np.flatnonzero(lab == i) for i in {root(i) for i in range(1, top + 1)}}
        plane = k in D["plane"]
        done = [v for i, v in parts.items() if plane and i in deep]
        rest = sorted((v for i, v in parts.items() if not (plane and i in deep)), key=len, reverse=True)
        if plane and rest or len(rest) > 1:
            jobs.append(dict(net=k, id=num[k], plane=plane, done=done, rest=rest, wide=int(any(fnmatch(k, w) for w in D["wide_nets"]))))

    occ, occ_v = np.zeros((2, 3, H, W), np.int16), np.zeros((H, W), np.int16)
    hist, hist_v = np.zeros((3, H, W), np.float32), np.zeros((H, W), np.float32)

    def disk(r):
        k = int(r / S)
        yy, xx = np.mgrid[-k:k + 1, -k:k + 1]
        m = np.hypot(yy, xx) * S < r - 1e-6
        return yy[m], xx[m]

    def spread(cells, r):
        """All cells closer than r to the given ones, per layer or for vias."""
        if not len(cells):
            return np.zeros(0, np.int64)
        dy, dx = disk(r)
        n, y, x = cells // (H * W), cells // W % H, cells % W
        yy, xx = (y[:, None] + dy).ravel(), (x[:, None] + dx).ravel()
        ok = (yy >= 0) & (yy < H) & (xx >= 0) & (xx < W)
        return np.unique(((np.repeat(n, len(dy)) * H + yy) * W + xx)[ok])

    def claim(j, sign):
        for c in (0, 1):
            occ[c].ravel()[j["claim"][c]] += sign
        occ_v.ravel()[j["claim"][2]] += sign

    def set_claim(j):
        t, v = np.array(sorted(j["cells"]), np.int64), np.array(sorted(j["vias"]), np.int64)
        w, all3 = WIDTH[j["wide"]] / 2, np.concatenate([v + m * H * W for m in range(3)]) if len(v) else v
        flat = t % (H * W)
        j["claim"] = [np.union1d(spread(t, w + GAP + WIDTH[c] / 2), spread(all3, VIA / 2 + GAP + WIDTH[c] / 2)) for c in (0, 1)]
        j["claim"].append(np.union1d(spread(np.unique(flat), w + GAP + VIA / 2), spread(v, VIA + GAP)))

    def route(j, pres):
        j["cells"], j["vias"], j["paths"], j["fail"] = set(), set(), [], 0
        args = (owner[j["wide"]], owner_v, occ[j["wide"]], occ_v, hist, hist_v, extra_t, extra_v, j["id"])
        goal = np.zeros((3, H, W), bool)

        def one(start, goals, to_plane):
            goal[:] = False
            for g in goals:
                goal.ravel()[g] = True
            c = np.concatenate(goals) if goals else np.zeros(1, np.int64)
            y, x = c // W % H, c % W
            end, at_via, back = go(*args, start, goal, to_plane, pres, (y.min(), y.max(), x.min(), x.max()), 22.)
            if end < 0:
                j["fail"] += 1
                return None
            p = [int(end)]
            while back[p[-1]] >= 0:
                p.append(int(back[p[-1]]))
            j["paths"].append(p)
            j["cells"].update(p)
            j["vias"].update(a % (H * W) for a, b in zip(p, p[1:]) if a // (H * W) != b // (H * W))
            if at_via:
                j["vias"].add(p[0] % (H * W))
            return p
        if j["plane"]:
            done = list(j["done"])
            for part in sorted(j["rest"], key=len):
                p = one(part, done, True)
                if p:
                    done += [part, np.array(p)]
        else:
            tree, left = j["rest"][0], list(j["rest"][1:])
            while left:
                p = one(tree, left, False)
                if p is None:
                    break
                hit = next(i for i, g in enumerate(left) if p[0] in g)
                tree = np.concatenate([tree, left.pop(hit), np.array(p)])
        set_claim(j)

    def clash(j):
        """Cells where this net is too close to another. Its own claim is counted once everywhere it lies."""
        t, v = np.array(sorted(j["cells"]), np.int64), np.array(sorted(j["vias"]), np.int64)
        return t[occ[j["wide"]].ravel()[t] > 1], v[occ_v.ravel()[v] > 1]
    size = lambda j: sum(len(r) for r in j["rest"])
    jobs.sort(key=lambda j: (j["plane"], size(j)))
    t0, pres, best = time.time(), .3, None
    todo = jobs
    if os.environ.get("WARM"):
        with open(os.path.join(folder, "out", "router_out.json")) as f:
            old = {o[0]: o for o in json.load(f)}
        cell = lambda a: (round((a[1] - y0) / S), round((a[0] - x0) / S))
        todo, pres = [], 2.
        for j in jobs:
            o = old.get(j["net"])
            if o is None or j["net"][1:] in os.environ.get("AGAIN", "").split(","):
                todo.append(j)
                continue
            j["paths"], j["fail"] = [], 0
            for n, a, c in o[2]:
                (ay, ax), (cy, cx) = cell(a), cell(c)
                k = max(abs(cy - ay), abs(cx - ax))
                j["paths"].append([(n * H + ay + (cy - ay) * i // k) * W + ax + (cx - ax) * i // k for i in range(k + 1)])
            j["cells"] = {k for p in j["paths"] for k in p}
            j["vias"] = {y * W + x for y, x in map(cell, o[3])}
            m, v = owner[j["wide"]].ravel()[sorted(j["cells"])], owner_v.ravel()[sorted(j["vias"])]
            if ((m != 0) & (m != j["id"])).any() or ((v != 0) & (v != j["id"])).any():      # a part has moved into its way
                todo.append(j)
                continue
            set_claim(j)
            claim(j, 1)
        print("starting again:", " ".join(j["net"][1:] for j in todo), flush=True)
    for turn in range(ROUNDS):
        for j in todo:
            if "claim" in j:
                claim(j, -1)
            route(j, pres)
            claim(j, 1)
        todo, spots = [], 0
        for j in jobs:
            t, v = clash(j)
            if len(t) or len(v):
                todo.append(j)
                spots += len(t) + len(v)
                hist.ravel()[spread(t, .15)] += MEMORY
                hist_v.ravel()[spread(v, .15)] += MEMORY
        fails = sum(j["fail"] for j in jobs)
        if best is None or (fails, len(todo), spots) < best[0]:
            best = ((fails, len(todo), spots), [(j["net"], j["wide"], [list(p) for p in j["paths"]], set(j["vias"])) for j in jobs])
        print("round %2d: %2d nets overlap in %4d cells, %d without a way, %3.0f s  %s" % (turn + 1, len(todo), spots, fails, time.time() - t0, " ".join(j["net"][1:] for j in todo[:9])), flush=True)
        if not todo or time.time() - t0 > float(os.environ.get("SECONDS_MAX", 540)):
            break
        pres = min(pres * 1.35, NOW_MAX)
    for j in jobs:
        if j["fail"]:
            print("NO WAY", j["net"], j["fail"])
    for j in todo:                                        # where nets still overlap, in mm from the board's centre
        t, v = clash(j)
        flat = np.concatenate([t % (H * W), v])
        n = sorted({"FIB"[k] for k in t // (H * W)}) + ["via"] * bool(len(v))
        y, x = (y1 + y0) / 2 - y0 - flat // W * S, flat % W * S - (x1 - x0) / 2
        print("overlap %-11s %4d cells on %-9s x %5.1f to %5.1f, y %5.1f to %5.1f" % (j["net"], len(flat), ",".join(n), x.min(), x.max(), y.min(), y.max()))

    out, at = [], lambda k: (round(x0 + k % W * S, 4), round(y0 + k // W % H * S, 4))
    for net, wide, paths, vias in best[1]:
        tracks = []
        for p in paths:
            i = 0
            while i < len(p) - 1:
                if p[i] // (H * W) != p[i + 1] // (H * W):
                    i += 1
                    continue
                step, k = p[i + 1] - p[i], i + 1
                while k + 1 < len(p) and p[k + 1] - p[k] == step:
                    k += 1
                tracks.append((p[i] // (H * W), at(p[i]), at(p[k])))
                i = k
        out.append((net, WIDTH[wide], tracks, [at(v) for v in vias]))
    with open(os.path.join(folder, "out", "router_out.json"), "w") as f:
        json.dump(out, f)
    print("ROUTED" if not todo and not fails else "NOT FINISHED", "%d nets, %d vias" % (len(out), sum(len(o[3]) for o in out)))


if __name__ == "__main__":
    folder = os.path.abspath(sys.argv[1]) if os.path.isdir(sys.argv[1]) else os.path.join(HERE, "..", sys.argv[1])
    folder = os.path.normpath(folder)
    if len(sys.argv) == 3:
        {"dump": dump, "write": write, "solve": solve}[sys.argv[2]](folder)
    else:
        subprocess.run([KICAD, os.path.abspath(__file__), folder, "dump"], check=True)
        solve(folder)
        subprocess.run([KICAD, os.path.abspath(__file__), folder, "write"], check=True)
