"""Frontier exploration and map scoring (no ROS)."""
import os

import numpy as np

from omni_robot.frontier import FrontierPlanner, clusters, frontier_mask
from omni_robot.warehouse_truth import interior_mask, obstacles_from_sdf, score_map, truth_grid

RES = 0.05
WORLD = os.path.join(os.path.dirname(__file__), '..', 'worlds', 'warehouse.sdf')


def room(known_cols):
    """4 x 3 m room, walls all round; only the first `known_cols` columns have been seen."""
    g = np.full((60, 80), -1, np.int16)
    g[:, :known_cols] = 0
    g[0, :known_cols] = g[-1, :known_cols] = 100
    g[:, 0] = 100
    return g


def test_frontier_is_the_edge_of_the_known_area():
    g = room(30)
    m = frontier_mask(g)
    assert m[:, 29].sum() == 58 and m.sum() == 58          # the boundary column, not the walls
    assert len(clusters(m)) == 1


def test_planner_goes_to_the_frontier_and_stops_when_done():
    p = FrontierPlanner()
    goal, info = p.plan(room(30), RES, (0.0, 0.0), (0.5, 1.5))
    assert goal is not None and 1.0 < goal[0] < 1.6       # near the edge at x = 1.5 m
    closed = room(80)
    closed[:, -1] = 100
    goal, info = p.plan(closed, RES, (0.0, 0.0), (0.5, 1.5))
    assert goal is None and info['frontiers'] == 0


def test_blacklist_skips_failed_goals():
    p = FrontierPlanner()
    g = room(30)
    first, _ = p.plan(g, RES, (0.0, 0.0), (0.5, 1.5))
    p.fail(first)
    second, _ = p.plan(g, RES, (0.0, 0.0), (0.5, 1.5))
    assert second is None or np.hypot(second[0] - first[0], second[1] - first[1]) >= 0.5


def test_tiny_frontiers_are_ignored():
    g = room(80)
    g[:, -1] = 100
    g[30, 40] = -1                                          # one unknown cell: sensor noise
    goal, info = FrontierPlanner().plan(g, RES, (0.0, 0.0), (0.5, 1.5))
    assert goal is None


def test_world_file_and_scoring():
    obs = obstacles_from_sdf(WORLD)
    names = [o[0] for o in obs]
    assert sum(n.startswith('shelf') for n in names) == 8
    assert sum(n.startswith('wall') for n in names) == 4
    assert not any(n.startswith('marker') for n in names)  # 2 mm floor markers are not obstacles
    origin, shape = (-8.0, -6.0), (240, 320)
    truth = truth_grid(obs, RES, origin, shape)
    free = interior_mask(obs, RES, origin, shape) & ~truth     # floor the robot can stand on
    surface = truth & (np.roll(free, 1, 0) | np.roll(free, -1, 0)
                       | np.roll(free, 1, 1) | np.roll(free, -1, 1))
    perfect = np.where(surface, 100, np.where(truth, -1, 0)).astype(np.int16)   # like SLAM
    s = score_map(perfect, RES, origin, obs)
    assert s['coverage'] == 1.0 and s['false_free'] == 0.0 and s['wall_error_mean_m'] == 0.0
    s = score_map(np.full(shape, -1, np.int16), RES, origin, obs)
    assert s['coverage'] == 0.0


def test_real_first_scan_from_gazebo_is_not_done():
    """Regression: the first speckled SLAM map of the 2026-12-06 Gazebo run (digitised from the
    result picture). The first planner version stopped here after 7 s without moving."""
    d = np.load(os.path.join(os.path.dirname(__file__), 'data', 'real_first_scan_map.npz'))
    goal, info = FrontierPlanner().plan(d['grid'], float(d['res']), tuple(d['origin']), (0.0, 0.0))
    assert goal is not None and info['candidates'] >= 5
    assert np.hypot(*goal) >= 0.5
