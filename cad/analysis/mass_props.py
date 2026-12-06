"""
Geometry verification + mass properties for the OmniBot spec (numpy).

  * Monte-Carlo volume, COM and inertia of every body / part / link
  * pairwise overlap check of every body against every other body
  * floor / footprint / LiDAR line-of-sight checks
  * writes OmniBot/expected.json  (Fusion compares its own CAD against this)
  * writes out/mass_props.json     (used for URDF + simulation)
  * renders out/preview_3d.png
"""
import os, sys, json, math
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "OmniBot"))
import omni_spec as S

OUT = os.path.join(HERE, "out")
os.makedirs(OUT, exist_ok=True)
rng = np.random.default_rng(7)
N_SAMPLES = 300_000
G = 9.81


# ---------------------------------------------------------------- shapes
def _basis(n):
    a = np.array([1.0, 0, 0]) if abs(n[0]) < 0.9 else np.array([0, 1.0, 0])
    u = np.cross(n, a); u /= np.linalg.norm(u)
    return u, np.cross(n, u)


def shape_mesh(sh, seg=28):
    """vertices (k,3) and faces (list of index lists) in part-local coordinates."""
    if sh["k"] == "and":                              # convex: hull of sampled interior points
        from scipy.spatial import ConvexHull
        V0, _ = shape_mesh(sh["parts"][0], seg)
        lo, hi = V0.min(0), V0.max(0)
        Q = lo + (hi - lo) * np.random.default_rng(3).random((60000, 3))
        Q = Q[shape_inside(sh, Q)]
        hull = ConvexHull(Q)
        return Q, [list(f) for f in hull.simplices]
    if sh["k"] == "box":
        c, d = np.array(sh["c"]), np.array(sh["d"])
        xd, yd = np.array(sh["xd"]), np.array(sh["yd"]); zd = np.cross(xd, yd)
        V = [c + sx * d[0] / 2 * xd + sy * d[1] / 2 * yd + sz * d[2] / 2 * zd
             for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
        F = [[0, 1, 3, 2], [4, 5, 7, 6], [0, 1, 5, 4], [2, 3, 7, 6], [0, 2, 6, 4], [1, 3, 7, 5]]
        return np.array(V), F
    if sh["k"] == "cyl":
        p1, p2 = np.array(sh["p1"]), np.array(sh["p2"])
        n = (p2 - p1) / np.linalg.norm(p2 - p1); u, v = _basis(n)
        t = np.linspace(0, 2 * np.pi, seg, endpoint=False)
        ring = lambda p, r: [p + r * (math.cos(a) * u + math.sin(a) * v) for a in t]
        V = ring(p1, sh["r1"]) + ring(p2, sh["r2"])
        F = [[i, (i + 1) % seg, seg + (i + 1) % seg, seg + i] for i in range(seg)]
        F += [list(range(seg)), list(range(seg, 2 * seg))]
        return np.array(V), F
    if sh["k"] == "oct":
        c = np.array(sh["c"]); rc = sh["f"] / 2 / math.cos(math.pi / 8)
        V = [c + np.array([rc * math.cos(math.pi / 8 + j * math.pi / 4), rc * math.sin(math.pi / 8 + j * math.pi / 4), s * sh["t"] / 2])
             for s in (-1, 1) for j in range(8)]
        F = [[j, (j + 1) % 8, 8 + (j + 1) % 8, 8 + j] for j in range(8)] + [list(range(8)), list(range(8, 16))]
        return np.array(V), F
    raise ValueError(sh["k"])


def shape_inside(sh, L):
    if sh["k"] == "and":
        m = shape_inside(sh["parts"][0], L)
        for q in sh["parts"][1:]:
            m &= shape_inside(q, L)
        return m
    if sh["k"] == "box":
        q = L - np.array(sh["c"])
        xd, yd = np.array(sh["xd"]), np.array(sh["yd"]); zd = np.cross(xd, yd)
        d = sh["d"]
        return (np.abs(q @ xd) < d[0] / 2) & (np.abs(q @ yd) < d[1] / 2) & (np.abs(q @ zd) < d[2] / 2)
    if sh["k"] == "cyl":
        p1, p2 = np.array(sh["p1"]), np.array(sh["p2"])
        a = p2 - p1; Ln = np.linalg.norm(a); n = a / Ln
        q = L - p1; s = q @ n
        perp = np.linalg.norm(q - np.outer(s, n), axis=1)
        r = sh["r1"] + (sh["r2"] - sh["r1"]) * np.clip(s / Ln, 0, 1)
        return (s > 0) & (s < Ln) & (perp < r)
    if sh["k"] == "oct":
        q = L - np.array(sh["c"])
        m = np.abs(q[:, 2]) < sh["t"] / 2
        for j in range(8):
            a = j * math.pi / 4
            m &= (q[:, 0] * math.cos(a) + q[:, 1] * math.sin(a)) < sh["f"] / 2
        return m
    raise ValueError(sh["k"])


def body_inside(b, L):
    m = np.zeros(len(L), bool)
    for sh in b["add"]:
        m |= shape_inside(sh, L)
    for sh in b["cut"]:
        m &= ~shape_inside(sh, L)
    return m


def R_of(p):
    return np.array(p["axes"]).T          # columns = local axes in world


def to_local(p, W):
    return (W - np.array(p["origin"])) @ R_of(p)


def to_world(p, L):
    return L @ R_of(p).T + np.array(p["origin"])


# ---------------------------------------------------------------- per-body sampling
parts = S.build_parts()
bodies = []          # flat list of dicts
for p in parts:
    for b in p["bodies"]:
        V = np.vstack([shape_mesh(sh)[0] for sh in b["add"]])
        lo, hi = V.min(0), V.max(0)
        Ls = lo + (hi - lo) * rng.random((N_SAMPLES, 3))
        m = body_inside(b, Ls)
        vol = m.mean() * np.prod(hi - lo)
        pts = to_world(p, Ls[m])
        Wv = to_world(p, V)
        bodies.append(dict(part=p["name"], name=b["name"], vol=vol, pts=pts, lo=Wv.min(0), hi=Wv.max(0),
                           body=b, p=p, n_in=int(m.sum())))
        if m.sum() < 1000:
            print("WARNING few samples in", p["name"], b["name"], m.sum())

# ---------------------------------------------------------------- per-part mass properties
part_props = {}
for p in parts:
    bs = [b for b in bodies if b["part"] == p["name"]]
    vol = sum(b["vol"] for b in bs)
    mass = p["mass"] if p["mass"] is not None else p["density"] * vol
    if not bs:   # point mass
        part_props[p["name"]] = dict(mass=mass, volume=0.0, com=np.array(p["origin"], float),
                                     pts=np.array([p["origin"]], float), w=np.array([mass]), p=p)
        continue
    pts = np.vstack([b["pts"] for b in bs])
    w = np.concatenate([np.full(len(b["pts"]), mass * b["vol"] / vol / len(b["pts"])) for b in bs])
    com_vol = np.vstack([b["pts"].mean(0) * b["vol"] for b in bs]).sum(0) / vol
    part_props[p["name"]] = dict(mass=mass, volume=vol, com=com_vol, pts=pts, w=w, p=p)


def inertia(pts, w, about):
    d = pts - about
    I = np.zeros((3, 3))
    r2 = (d ** 2).sum(1)
    for i in range(3):
        for j in range(3):
            I[i, j] = np.sum(w * ((r2 if i == j else 0) - d[:, i] * d[:, j]))
    return I


all_pts = np.vstack([v["pts"] for v in part_props.values()])
all_w = np.concatenate([v["w"] for v in part_props.values()])
M = all_w.sum()
cog = (all_pts * all_w[:, None]).sum(0) / M
I_cog = inertia(all_pts, all_w, cog)

links = {}
for v in part_props.values():
    ln = v["p"]["link"]
    links.setdefault(ln, []).append(v)
link_props = {}
for ln, vs in links.items():
    P_ = np.vstack([v["pts"] for v in vs]); W_ = np.concatenate([v["w"] for v in vs])
    m = W_.sum(); c = (P_ * W_[:, None]).sum(0) / m
    link_props[ln] = dict(mass=float(m), com_world=c.tolist(), inertia_about_com_world=inertia(P_, W_, c).tolist())

# ---------------------------------------------------------------- overlap check
overlaps = []
for i, a in enumerate(bodies):
    sub_a = a["pts"][:: max(1, len(a["pts"]) // 30000)]
    for b in bodies[i + 1:]:
        if np.any(a["hi"] < b["lo"]) or np.any(b["hi"] < a["lo"]):
            continue
        inb = body_inside(b["body"], to_local(b["p"], sub_a))
        frac = inb.mean()
        if frac > 2e-4:
            overlaps.append((a["part"] + "/" + a["name"], b["part"] + "/" + b["name"],
                             round(float(frac * a["vol"] * 1e6), 4)))

# ---------------------------------------------------------------- other checks
zmin = min(b["lo"][2] for b in bodies)
below_floor = [b["part"] + "/" + b["name"] for b in bodies if b["lo"][2] < -1e-6]
pts_all = np.vstack([b["pts"] for b in bodies])
r_max = float(np.max(np.hypot(pts_all[:, 0], pts_all[:, 1])))
height = float(pts_all[:, 2].max())
blockers = []          # anything (other than the LiDAR) reaching the scan plane band
for b in bodies:
    if b["part"] in ("lidar",):
        continue
    if b["hi"][2] > S.LIDAR_SCAN_Z - 0.005:
        blockers.append(b["part"] + "/" + b["name"])
wheel_bottom = {nm: float(min(b["lo"][2] for b in bodies if b["part"] == "wheel_" + nm)) for nm, _ in S.CORNERS}

h = S.WHEEL_XY
a_tip = G * (h - max(abs(cog[0]), abs(cog[1]))) / cog[2]
loads = {}
for nm, sx, sy in (("FL", 1, 1), ("FR", 1, -1), ("RL", -1, 1), ("RR", -1, -1)):
    loads[nm] = M * G / 4 * (1 + sx * cog[0] / h) * (1 + sy * cog[1] / h)

# ---------------------------------------------------------------- outputs
expected = {}
for nm, v in part_props.items():
    if v["volume"] > 0:
        expected[nm] = dict(volume_cm3=round(float(v["volume"] * 1e6), 4),
                            com_cm=[round(float(c * 100), 4) for c in v["com"]],
                            n_bodies=len(v["p"]["bodies"]))
json.dump(dict(parts=expected, total_mass_kg=round(float(M), 3), cog_m=[round(float(c), 4) for c in cog],
               note="Monte-Carlo reference values (about 0.3 % noise) generated by analysis/mass_props.py"),
          open(os.path.join(HERE, "..", "OmniBot", "expected.json"), "w"), indent=1)

groups = {}
for v in part_props.values():
    groups[v["p"]["group"]] = groups.get(v["p"]["group"], 0) + v["mass"]
res = dict(total_mass_kg=float(M), cog_m=cog.tolist(), inertia_about_cog_kgm2=I_cog.tolist(),
           mass_by_group=groups, parts={k: dict(mass=float(v["mass"]), volume_cm3=float(v["volume"] * 1e6),
                                                 group=v["p"]["group"], link=v["p"]["link"])
                                         for k, v in part_props.items()},
           links=link_props, tip_over_accel_mps2=float(a_tip), wheel_loads_N=loads,
           max_radius_m=r_max, height_m=height, overlaps=overlaps, below_floor=below_floor,
           lidar_scan_z_m=S.LIDAR_SCAN_Z, lidar_blockers=blockers, wheel_bottom_z=wheel_bottom,
           n_bodies=len(bodies), n_parts=len([p for p in parts if p["bodies"]]))
json.dump(res, open(os.path.join(OUT, "mass_props.json"), "w"), indent=2)

print("parts %d, bodies %d" % (res["n_parts"], res["n_bodies"]))
print("TOTAL MASS %.3f kg  COG (%.4f, %.4f, %.4f) m" % (M, *cog))
print("I_cog diag %.4f %.4f %.4f  max offdiag %.5f" % (I_cog[0, 0], I_cog[1, 1], I_cog[2, 2],
      np.max(np.abs(I_cog - np.diag(np.diag(I_cog))))))
print("groups", {k: round(v, 3) for k, v in groups.items()})
for k in sorted(part_props, key=lambda k: -part_props[k]["mass"])[:12]:
    print("   %-18s %.3f kg" % (k, part_props[k]["mass"]))
print("links", {k: round(v["mass"], 3) for k, v in link_props.items()})
print("wheel link Izz-about-axle check:", {k: round(np.array(v["inertia_about_com_world"]).trace() / 2, 6)
                                           for k, v in link_props.items() if k.startswith("wheel")})
print("tip-over accel %.1f m/s2, wheel loads %s" % (a_tip, {k: round(v, 2) for k, v in loads.items()}))
print("max radius %.4f m, height %.4f m, wheel bottoms %s" % (r_max, height, wheel_bottom))
print("below floor:", below_floor or "none")
print("LiDAR scan z %.3f, blockers: %s" % (S.LIDAR_SCAN_Z, blockers or "none"))
print("OVERLAPS:", overlaps if overlaps else "none")

# ---------------------------------------------------------------- 3D preview
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

fig = plt.figure(figsize=(15, 6.5))
views = [(28, -55, "Isometric"), (90, -90, "Top (front = right)"), (0, -90, "Front-side")]
for k, (el, az, title) in enumerate(views):
    ax = fig.add_subplot(1, 3, k + 1, projection="3d")
    polys, cols = [], []
    for p in parts:
        for b in p["bodies"]:
            rgb = np.array(S.PALETTE[b["color"]]) / 255.0
            for sh in b["add"]:
                V, F = shape_mesh(sh, 20)
                W = to_world(p, V)
                for f in F:
                    polys.append(W[f]); cols.append(rgb)
    pc = Poly3DCollection(polys, facecolors=cols, edgecolors=(0, 0, 0, 0.15), linewidths=0.2)
    ax.add_collection3d(pc)
    ax.set_xlim(-0.25, 0.25); ax.set_ylim(-0.25, 0.25); ax.set_zlim(0, 0.25)
    ax.set_box_aspect((1, 1, 0.5)); ax.view_init(el, az); ax.set_title(title)
    ax.set_xlabel("x"); ax.set_ylabel("y")
fig.suptitle("OmniBot spec preview (holes not drawn): %.2f kg, COG %.0f mm high" % (M, cog[2] * 1000))
fig.savefig(os.path.join(OUT, "preview_3d.png"), dpi=105, bbox_inches="tight")
print("preview written")
