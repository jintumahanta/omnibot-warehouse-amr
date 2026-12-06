"""Ground-truth floor plan from the Gazebo world file, and map scoring (numpy only, no ROS).

The SLAM map frame equals the world frame (SLAM starts at the spawn pose 0, 0, yaw 0), so a map
cell can be compared directly with the obstacles written in the .sdf file.
"""
import math
import xml.etree.ElementTree as ET

import numpy as np

from omni_robot.frontier import OCC

MIN_HEIGHT = 0.05        # floor markers (2 mm boxes) are not obstacles for a LiDAR at 0.165 m


def obstacles_from_sdf(path):
    """Static box obstacles: list of (name, cx, cy, sx, sy, yaw)."""
    out = []
    for model in ET.parse(path).getroot().iter('model'):
        name = model.get('name')
        pose = [float(v) for v in (model.findtext('pose') or '0 0 0 0 0 0').split()]
        for col in model.iter('collision'):
            size = col.findtext('geometry/box/size')
            if not size:
                continue
            sx, sy, sz = (float(v) for v in size.split())
            if sz < MIN_HEIGHT:
                continue
            out.append((name, pose[0], pose[1], sx, sy, pose[5] if len(pose) > 5 else 0.0))
    return out


def truth_grid(obstacles, res, origin, shape):
    """Boolean grid of true obstacle cells (cell centres inside any box)."""
    rows, cols = shape
    xs = origin[0] + (np.arange(cols) + 0.5) * res
    ys = origin[1] + (np.arange(rows) + 0.5) * res
    X, Y = np.meshgrid(xs, ys)
    occ = np.zeros(shape, bool)
    for _, cx, cy, sx, sy, yaw in obstacles:
        c, s = math.cos(yaw), math.sin(yaw)
        u = (X - cx) * c + (Y - cy) * s
        v = -(X - cx) * s + (Y - cy) * c
        occ |= (np.abs(u) <= sx / 2) & (np.abs(v) <= sy / 2)
    return occ


def interior_mask(obstacles, res, origin, shape):
    """Cells inside the outer walls (the area a perfect map should cover)."""
    walls = [o for o in obstacles if o[0].startswith('wall')]
    if not walls:
        return np.ones(shape, bool)
    xmin = max(o[1] + o[3] / 2 for o in walls if o[1] < -1)
    xmax = min(o[1] - o[3] / 2 for o in walls if o[1] > 1)
    ymin = max(o[2] + o[4] / 2 for o in walls if o[2] < -1)
    ymax = min(o[2] - o[4] / 2 for o in walls if o[2] > 1)
    rows, cols = shape
    xs = origin[0] + (np.arange(cols) + 0.5) * res
    ys = origin[1] + (np.arange(rows) + 0.5) * res
    X, Y = np.meshgrid(xs, ys)
    return (X > xmin) & (X < xmax) & (Y > ymin) & (Y < ymax)


def score_map(grid, res, origin, obstacles):
    """Compare an occupancy grid with the world file.

    coverage       share of the truly free floor that the map shows as free
    false_free     share of cells the map calls free that are really inside an obstacle
    outline_seen   share of the true obstacle surfaces with a mapped obstacle within 10 cm
    wall_error     distance from each mapped obstacle cell to the nearest true obstacle surface (m)
    """
    true_occ = truth_grid(obstacles, res, origin, grid.shape)
    inside = interior_mask(obstacles, res, origin, grid.shape)
    true_free = inside & ~true_occ
    m_free = (grid >= 0) & (grid < OCC)
    m_occ = grid >= OCC
    coverage = float((true_free & m_free).sum() / max(1, true_free.sum()))
    false_free = float((m_free & true_occ).sum() / max(1, m_free.sum()))
    # true obstacle surfaces: obstacle cells touching truly free floor (what a LiDAR can see)
    near_free = np.zeros_like(true_free)
    near_free[1:, :] |= true_free[:-1, :]
    near_free[:-1, :] |= true_free[1:, :]
    near_free[:, 1:] |= true_free[:, :-1]
    near_free[:, :-1] |= true_free[:, 1:]
    edge = true_occ & near_free
    # mapped obstacle cells near the warehouse (walls sit just outside the interior)
    pad = int(round(0.3 / res))
    region = np.zeros_like(inside)
    ir, ic = np.nonzero(inside)
    r0, r1 = max(0, ir.min() - pad), ir.max() + pad + 1
    c0, c1 = max(0, ic.min() - pad), ic.max() + pad + 1
    region[r0:r1, c0:c1] = True
    mr, mc = np.nonzero(m_occ & region)
    er, ec = np.nonzero(edge)

    def nearest(a_r, a_c, b_r, b_c):
        """distance (m) from each cell of A to the nearest cell of B, exact, chunked"""
        B = np.stack([b_r, b_c], 1).astype(float)
        out = []
        for i in range(0, len(a_r), 1500):
            A = np.stack([a_r[i:i + 1500], a_c[i:i + 1500]], 1).astype(float)
            out.append(np.sqrt(((A[:, None, :] - B[None, :, :]) ** 2).sum(-1)).min(1))
        return np.concatenate(out) * res if out else np.array([])

    d = nearest(mr, mc, er, ec) if len(mr) and len(er) else np.array([])
    seen_d = nearest(er, ec, mr, mc) if len(mr) and len(er) else np.array([])
    seen = float((seen_d <= 0.10).mean()) if len(seen_d) else 0.0
    return {
        'coverage': coverage,
        'false_free': false_free,
        'outline_seen': seen,
        'wall_error_mean_m': float(d.mean()) if len(d) else float('nan'),
        'wall_error_p95_m': float(np.percentile(d, 95)) if len(d) else float('nan'),
        'true_free_m2': float(true_free.sum() * res * res),
        'mapped_free_m2': float(m_free.sum() * res * res),
    }
