"""Triangle meshes of the spec shapes (no external mesh libraries).

  * box / cylinder / cone / octagon prisms
  * convex intersections ("and" shapes) via convex hull of sampled points
  * plates with real circular holes: polygon-with-holes ear clipping, then extrusion
  * binary STL writer
"""
import math
import struct
import numpy as np


# ---------------------------------------------------------------- 2D polygon with holes
def _area2(p):
    return sum(p[i][0] * p[(i + 1) % len(p)][1] - p[(i + 1) % len(p)][0] * p[i][1] for i in range(len(p)))


def _cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def _in_tri(p, a, b, c):
    d1, d2, d3 = _cross(a, b, p), _cross(b, c, p), _cross(c, a, p)
    return d1 > 1e-15 and d2 > 1e-15 and d3 > 1e-15


def _merge_hole(P, H):
    """Bridge hole H (clockwise) into polygon P (counter-clockwise)."""
    im = max(range(len(H)), key=lambda i: (H[i][0], -H[i][1]))
    M = H[im]
    best, iv = None, None
    for i in range(len(P)):
        a, b = P[i], P[(i + 1) % len(P)]
        if (a[1] - M[1]) * (b[1] - M[1]) > 0 or a[1] == b[1]:
            continue
        t = (M[1] - a[1]) / (b[1] - a[1])
        x = a[0] + t * (b[0] - a[0])
        if x >= M[0] and (best is None or x < best):
            best = x
            iv = i if a[0] > b[0] else (i + 1) % len(P)
    if iv is None:
        raise RuntimeError("hole bridge failed")
    I = (best, M[1])
    V = P[iv]
    # a reflex vertex inside triangle M-I-V would block the bridge: take the one closest in angle
    cand = []
    for j, q in enumerate(P):
        if j == iv or q == V:
            continue
        prev, nxt = P[j - 1], P[(j + 1) % len(P)]
        reflex = _cross(prev, q, nxt) <= 0
        if reflex and _in_tri(q, M, I, V) if _cross(M, I, V) > 0 else reflex and _in_tri(q, M, V, I):
            ang = abs(math.atan2(q[1] - M[1], q[0] - M[0]))
            cand.append((ang, math.hypot(q[0] - M[0], q[1] - M[1]), j))
    if cand:
        iv = min(cand)[2]
    return P[:iv + 1] + H[im:] + H[:im + 1] + P[iv:]


def triangulate(outer, holes=()):
    """Ear clipping. outer CCW, holes CW (fixed automatically). Returns list of 2D triangles."""
    P = [tuple(map(float, p)) for p in outer]
    if _area2(P) < 0:
        P.reverse()
    hs = []
    for h in holes:
        h = [tuple(map(float, p)) for p in h]
        if _area2(h) > 0:
            h.reverse()
        hs.append(h)
    for h in sorted(hs, key=lambda h: -max(p[0] for p in h)):
        P = _merge_hole(P, h)
    tris = []
    V = list(P)
    guard = 0
    while len(V) > 3 and guard < 100000:
        guard += 1
        n = len(V)
        found = False
        for i in range(n):
            a, b, c = V[i - 1], V[i], V[(i + 1) % n]
            if _cross(a, b, c) <= 1e-15:
                continue
            ok = True
            for q in V:
                if q in (a, b, c):
                    continue
                if _in_tri(q, a, b, c):
                    ok = False
                    break
            if ok:
                tris.append((a, b, c))
                del V[i]
                found = True
                break
        if not found:
            raise RuntimeError("ear clipping stuck with %d vertices" % len(V))
    if len(V) == 3:
        tris.append(tuple(V))
    return tris


def extrude(outer, holes, z0, z1):
    """Prism of a polygon with holes between z0 and z1. Returns (V, F) triangles."""
    tris = triangulate(outer, holes)
    V, F = [], []

    def add(p):
        V.append(p)
        return len(V) - 1
    for a, b, c in tris:
        ia, ib, ic = add((a[0], a[1], z1)), add((b[0], b[1], z1)), add((c[0], c[1], z1))
        F.append((ia, ib, ic))
        ja, jb, jc = add((a[0], a[1], z0)), add((b[0], b[1], z0)), add((c[0], c[1], z0))
        F.append((ja, jc, jb))
    for loop, outward in [(outer, True)] + [(h, False) for h in holes]:
        L = list(loop)
        ccw = _area2(L) > 0
        for i in range(len(L)):
            p, q = L[i], L[(i + 1) % len(L)]
            a0, b0 = add((p[0], p[1], z0)), add((q[0], q[1], z0))
            a1, b1 = add((p[0], p[1], z1)), add((q[0], q[1], z1))
            if ccw == outward:
                F += [(a0, b0, b1), (a0, b1, a1)]
            else:
                F += [(a0, b1, b0), (a0, a1, b1)]
    return np.array(V), F


def circle(cx, cy, r, n=40):
    return [(cx + r * math.cos(2 * math.pi * k / n), cy + r * math.sin(2 * math.pi * k / n)) for k in range(n)]


# ---------------------------------------------------------------- 3D primitives
def _basis(n):
    a = np.array([1.0, 0, 0]) if abs(n[0]) < 0.9 else np.array([0, 1.0, 0])
    u = np.cross(n, a)
    u /= np.linalg.norm(u)
    return u, np.cross(n, u)


def prim_mesh(sh, seg=32, inside_fn=None):
    """Closed triangle mesh (V, F) of one spec shape, in part-local coordinates."""
    if sh["k"] == "box":
        c, d = np.array(sh["c"]), np.array(sh["d"])
        xd, yd = np.array(sh["xd"]), np.array(sh["yd"])
        zd = np.cross(xd, yd)
        V = [c + sx * d[0] / 2 * xd + sy * d[1] / 2 * yd + sz * d[2] / 2 * zd
             for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
        quads = [(0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4), (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5)]
        F = []
        for q in quads:
            F += [(q[0], q[2], q[1]), (q[0], q[3], q[2])]
        return np.array(V), F
    if sh["k"] == "cyl":
        p1, p2 = np.array(sh["p1"]), np.array(sh["p2"])
        n = (p2 - p1) / np.linalg.norm(p2 - p1)
        u, v = _basis(n)
        t = np.linspace(0, 2 * np.pi, seg, endpoint=False)
        V = [p1 + sh["r1"] * (math.cos(a) * u + math.sin(a) * v) for a in t]
        V += [p2 + sh["r2"] * (math.cos(a) * u + math.sin(a) * v) for a in t]
        V += [p1, p2]
        c1, c2 = 2 * seg, 2 * seg + 1
        F = []
        for i in range(seg):
            j = (i + 1) % seg
            F += [(i, j, seg + j), (i, seg + j, seg + i), (c1, j, i), (c2, seg + i, seg + j)]
        return np.array(V), F
    if sh["k"] == "oct":
        c = np.array(sh["c"])
        rc = sh["f"] / 2 / math.cos(math.pi / 8)
        ring = [(rc * math.cos(math.pi / 8 + j * math.pi / 4), rc * math.sin(math.pi / 8 + j * math.pi / 4)) for j in range(8)]
        V, F = extrude(ring, [], -sh["t"] / 2, sh["t"] / 2)
        return V + c, F
    if sh["k"] == "and":
        from scipy.spatial import ConvexHull
        V0, _ = prim_mesh(sh["parts"][0], seg)
        lo, hi = V0.min(0), V0.max(0)
        Q = lo + (hi - lo) * np.random.default_rng(5).random((80000, 3))
        Q = Q[inside_fn(sh, Q)]
        hull = ConvexHull(Q)
        Vh = Q[hull.vertices]
        remap = {int(k): i for i, k in enumerate(hull.vertices)}
        F = []
        cen = Vh.mean(0)
        for s in hull.simplices:
            a, b, c = (remap[int(k)] for k in s)
            nrm = np.cross(Vh[b] - Vh[a], Vh[c] - Vh[a])
            F.append((a, b, c) if nrm @ (Vh[a] - cen) > 0 else (a, c, b))
        return Vh, F
    raise ValueError(sh["k"])


def plate_with_holes(oct_shape, cut_shapes, seg=40):
    """Octagon plate (axis z) minus vertical cylindrical holes -> exact mesh."""
    c = np.array(oct_shape["c"])
    rc = oct_shape["f"] / 2 / math.cos(math.pi / 8)
    outer = [(c[0] + rc * math.cos(math.pi / 8 + j * math.pi / 4), c[1] + rc * math.sin(math.pi / 8 + j * math.pi / 4))
             for j in range(8)]
    holes = [circle(h["p1"][0], h["p1"][1], h["r1"], seg) for h in cut_shapes]
    return extrude(outer, holes, c[2] - oct_shape["t"] / 2, c[2] + oct_shape["t"] / 2)


def mesh_volume(V, F):
    V = np.asarray(V)
    return sum(np.dot(V[a], np.cross(V[b], V[c])) for a, b, c in F) / 6.0


# ---------------------------------------------------------------- STL
def write_stl(path, V, F, name="mesh"):
    V = np.asarray(V, dtype=float)
    with open(path, "wb") as f:
        f.write(struct.pack("<80sI", name.encode()[:80].ljust(80, b" "), len(F)))
        for a, b, c in F:
            n = np.cross(V[b] - V[a], V[c] - V[a])
            ln = np.linalg.norm(n)
            n = n / ln if ln > 0 else n
            f.write(struct.pack("<12fH", *n, *V[a], *V[b], *V[c], 0))
