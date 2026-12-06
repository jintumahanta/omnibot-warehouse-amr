"""Frontier-based exploration on an occupancy grid (numpy only, no ROS: unit-testable).

Grid convention (nav_msgs/OccupancyGrid): -1 unknown, 0..100 occupancy probability.
grid[row, col], row = y index, col = x index; world (x, y) = origin + (col + 0.5, row + 0.5) * res.

A frontier is a free cell next to an unknown cell: the edge of what the robot has seen.
Driving to frontiers until none are left maps everything the robot can reach.
"""
from collections import deque
import math

import numpy as np

OCC = 50                        # occupancy >= OCC counts as an obstacle
N4 = ((1, 0), (-1, 0), (0, 1), (0, -1))
N8 = N4 + ((1, 1), (1, -1), (-1, 1), (-1, -1))


def neighbour_count(mask):
    """Number of True cells among the 8 neighbours of every cell."""
    p = np.pad(mask.astype(np.int8), 1)
    return sum(p[1 + dr:p.shape[0] - 1 + dr, 1 + dc:p.shape[1] - 1 + dc] for dr, dc in N8)


def fill_speckle(grid, rounds=2):
    """SLAM marks a cell free only after several rays cross it, so early maps are speckled:
    thin free rays with unknown gaps between them. An unknown cell with >= 5 free neighbours is
    such a gap, not unexplored space: treat it as free so it does not count as a frontier."""
    g = grid.copy()
    for _ in range(rounds):
        free = (g >= 0) & (g < OCC)
        g[(g < 0) & (neighbour_count(free) >= 5)] = 0
    return g


def frontier_mask(grid):
    free = (grid >= 0) & (grid < OCC)
    unk = grid < 0
    near = np.zeros_like(unk)
    near[1:, :] |= unk[:-1, :]
    near[:-1, :] |= unk[1:, :]
    near[:, 1:] |= unk[:, :-1]
    near[:, :-1] |= unk[:, 1:]
    return free & near


def segments(cells, tile):
    """Split one frontier cluster into pieces of at most tile x tile cells. A frontier that rings
    the robot has its centre on the robot; its pieces have centres on the frontier itself."""
    keys = cells // tile
    out = {}
    for k, cell in zip(map(tuple, keys), cells):
        out.setdefault(k, []).append(cell)
    return [np.array(v) for v in out.values()]


def clusters(mask):
    """8-connected groups of True cells -> list of (n, 2) arrays of (row, col)."""
    seen = np.zeros_like(mask)
    out = []
    rows, cols = mask.shape
    for r0, c0 in zip(*np.nonzero(mask)):
        if seen[r0, c0]:
            continue
        seen[r0, c0] = True
        q, cells = deque([(r0, c0)]), []
        while q:
            r, c = q.popleft()
            cells.append((r, c))
            for dr, dc in N8:
                rr, cc = r + dr, c + dc
                if 0 <= rr < rows and 0 <= cc < cols and mask[rr, cc] and not seen[rr, cc]:
                    seen[rr, cc] = True
                    q.append((rr, cc))
        out.append(np.array(cells))
    return out


def obstacle_distance(grid, max_cells):
    """Distance (cells, 8-connected BFS) from each cell to the nearest obstacle, capped."""
    dist = np.full(grid.shape, max_cells, dtype=np.int32)
    q = deque()
    for r, c in zip(*np.nonzero(grid >= OCC)):
        dist[r, c] = 0
        q.append((r, c))
    rows, cols = grid.shape
    while q:
        r, c = q.popleft()
        d = dist[r, c] + 1
        if d >= max_cells:
            continue
        for dr, dc in N8:
            rr, cc = r + dr, c + dc
            if 0 <= rr < rows and 0 <= cc < cols and dist[rr, cc] > d:
                dist[rr, cc] = d
                q.append((rr, cc))
    return dist


def path_distance(grid, start, passable):
    """BFS distance in cells from start over passable cells (inf where unreachable)."""
    rows, cols = grid.shape
    dist = np.full(grid.shape, np.inf)
    r0, c0 = start
    if not (0 <= r0 < rows and 0 <= c0 < cols):
        return dist
    dist[r0, c0] = 0.0
    q = deque([(r0, c0)])
    diag = math.sqrt(2.0)
    while q:
        r, c = q.popleft()
        for dr, dc in N8:
            rr, cc = r + dr, c + dc
            if 0 <= rr < rows and 0 <= cc < cols and passable[rr, cc]:
                nd = dist[r, c] + (diag if dr and dc else 1.0)
                if nd < dist[rr, cc] - 1e-9:
                    dist[rr, cc] = nd
                    q.append((rr, cc))
    return dist


class FrontierPlanner:
    """Picks the next exploration goal.

    min_frontier_m  ignore frontiers shorter than this (noise, gaps under shelves)
    clearance_m     goal must be this far from any obstacle (robot radius 0.25 m + margin)
    search_m        look this far around a frontier's centre for a safe goal cell
    size_weight     metres of travel worth 1 m of frontier length (bigger = prefer big unknowns)
    blacklist_m     never retry within this distance of a goal that failed
    """

    def __init__(self, min_frontier_m=0.4, clearance_m=0.35, search_m=0.8, size_weight=0.5,
                 blacklist_m=0.5, segment_m=1.0):
        self.min_frontier_m = min_frontier_m
        self.clearance_m = clearance_m
        self.search_m = search_m
        self.size_weight = size_weight
        self.blacklist_m = blacklist_m
        self.segment_m = segment_m
        self.blacklist = []

    def fail(self, xy):
        self.blacklist.append(tuple(xy))

    def plan(self, grid, res, origin, robot_xy):
        """Return (goal_xy, info). goal None: info['reason'] is 'done' (no frontier left) or
        'unreachable' (frontiers exist but no safe goal could be found, even relaxed)."""
        grid = fill_speckle(grid)
        goal, info = self._plan(grid, res, origin, robot_xy, self.clearance_m, self.search_m)
        if goal is None and info['frontiers'] > 0:
            goal, info = self._plan(grid, res, origin, robot_xy, 0.28, 1.5)   # relaxed retry
            info['relaxed'] = True
        if goal is None:
            info['reason'] = 'unreachable' if info['frontiers'] > 0 else 'done'
        return goal, info

    def _plan(self, grid, res, origin, robot_xy, clearance_m, search_m):
        def to_cell(x, y):
            return int((y - origin[1]) / res), int((x - origin[0]) / res)

        def to_xy(r, c):
            return origin[0] + (c + 0.5) * res, origin[1] + (r + 0.5) * res

        tile = max(2, int(self.segment_m / res))
        fronts = [s for f in clusters(frontier_mask(grid))
                  if len(f) * res >= self.min_frontier_m
                  for s in segments(f, tile) if len(s) * res >= self.min_frontier_m / 2]
        info = {'frontiers': len(fronts), 'candidates': 0}
        if not fronts:
            return None, info
        clear_cells = int(math.ceil(clearance_m / res))
        odist = obstacle_distance(grid, clear_cells + 1)
        free = (grid >= 0) & (grid < OCC)
        safe = free & (odist >= clear_cells)
        # Nav2 plans through unknown space too, so reachability does as well (not through walls)
        passable = (grid < OCC) & (odist >= max(1, clear_cells // 2))
        start = to_cell(*robot_xy)
        rs = max(1, int(0.3 / res))
        r0, c0 = start
        passable[max(0, r0 - rs):r0 + rs + 1, max(0, c0 - rs):c0 + rs + 1] |= \
            free[max(0, r0 - rs):r0 + rs + 1, max(0, c0 - rs):c0 + rs + 1]
        pdist = path_distance(grid, start, passable)

        best = None
        win = int(search_m / res)
        for f in fronts:
            cr, cc = f.mean(axis=0)
            r_lo, r_hi = int(max(0, cr - win)), int(min(grid.shape[0], cr + win + 1))
            c_lo, c_hi = int(max(0, cc - win)), int(min(grid.shape[1], cc + win + 1))
            sub = safe[r_lo:r_hi, c_lo:c_hi] & np.isfinite(pdist[r_lo:r_hi, c_lo:c_hi])
            if not sub.any():
                continue
            rr, cl = np.nonzero(sub)
            rr, cl = rr + r_lo, cl + c_lo
            k = np.argmin((rr - cr) ** 2 + (cl - cc) ** 2)
            gr, gc = int(rr[k]), int(cl[k])
            gxy = to_xy(gr, gc)
            if any(math.hypot(gxy[0] - b[0], gxy[1] - b[1]) < self.blacklist_m
                   for b in self.blacklist):
                continue
            if math.hypot(gxy[0] - robot_xy[0], gxy[1] - robot_xy[1]) < 0.5:
                continue                       # already standing there: the map will update
            info['candidates'] += 1
            cost = pdist[gr, gc] * res - self.size_weight * len(f) * res
            if best is None or cost < best[0]:
                best = (cost, gxy, len(f) * res, to_xy(cr, cc))
        if best is None:
            return None, info
        info.update(goal=best[1], frontier_m=best[2], frontier_centre=best[3], cost=best[0])
        return best[1], info


def map_stats(grid, res):
    known = grid >= 0
    return {'known_m2': float(known.sum() * res * res),
            'free_m2': float(((grid >= 0) & (grid < OCC)).sum() * res * res),
            'occupied_m2': float((grid >= OCC).sum() * res * res)}
