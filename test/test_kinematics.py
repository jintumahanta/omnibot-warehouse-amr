"""Unit tests that need no ROS: kinematics, wheel odometry, result logging."""
import csv
import math
import os
import random

import pytest

from omni_robot.kinematics import OmniKinematics, WheelOdometry
from omni_robot.mission_metrics import CSV_FIELDS, append_row, wrap

KIN = OmniKinematics(0.05, 0.15, 0.15)


def test_inverse_forward_round_trip():
    random.seed(0)
    for _ in range(200):
        v = (random.uniform(-1, 1), random.uniform(-1, 1), random.uniform(-2, 2))
        assert KIN.forward(KIN.inverse(*v)) == pytest.approx(v, abs=1e-12)


def test_known_wheel_speeds():
    # pure forward 0.5 m/s: every wheel turns at 0.5 * cos45 / 0.05 = 7.07 rad/s
    assert KIN.inverse(0.5, 0.0, 0.0) == pytest.approx([7.0711] * 4, abs=1e-4)
    # busiest wheel, 0.5 m/s diagonal + 1.5 rad/s spin: (0.5 + 0.2121 * 1.5) / 0.05 = 16.36 rad/s
    v = 0.5 / math.sqrt(2)
    assert max(abs(w) for w in KIN.inverse(v, v, 1.5)) == pytest.approx(16.364, abs=1e-3)


def test_scaling_keeps_direction():
    ws = KIN.inverse(1.0, 0.5, 0.0)            # wants 26.6 deg, exceeds the wheel limit
    scaled = KIN.scale(ws, 12.0)
    assert max(abs(w) for w in scaled) == pytest.approx(12.0)
    vx, vy, _ = KIN.forward(scaled)
    assert math.degrees(math.atan2(vy, vx)) == pytest.approx(26.565, abs=1e-3)
    clipped = [max(-12.0, min(12.0, w)) for w in ws]      # the naive way bends the path
    vx, vy, _ = KIN.forward(clipped)
    assert abs(math.degrees(math.atan2(vy, vx)) - 26.565) > 5


def test_wheel_odometry_straight_line_and_arc():
    odo = WheelOdometry(KIN)
    ws = KIN.inverse(0.3, -0.2, 0.0)
    for k in range(501):                       # 5 s at 100 Hz
        odo.update(k * 0.01, ws)
    assert (odo.x, odo.y, odo.th) == pytest.approx((1.5, -1.0, 0.0), abs=1e-9)

    odo.reset()
    v, w = 0.4, 0.5                            # circle of radius 0.8 m, quarter turn
    ws = KIN.inverse(v, 0.0, w)
    t_end = (math.pi / 2) / w
    n = 2000
    for k in range(n + 1):
        odo.update(k * t_end / n, ws)
    r = v / w
    assert odo.x == pytest.approx(r, abs=1e-4)
    assert odo.y == pytest.approx(r, abs=1e-4)
    assert odo.th == pytest.approx(math.pi / 2, abs=1e-9)


def test_wheel_odometry_ignores_gaps_and_picks_names():
    odo = WheelOdometry(KIN)
    names = ['wheel_rr_joint', 'wheel_fl_joint', 'other', 'wheel_rl_joint', 'wheel_fr_joint']
    vels = [4.0, 1.0, 9.9, 3.0, 2.0]
    assert odo.wheel_speeds(names, vels) == [1.0, 2.0, 3.0, 4.0]
    assert odo.wheel_speeds(['wheel_fl_joint'], [1.0]) is None
    ws = KIN.inverse(1.0, 0.0, 0.0)
    odo.update(0.0, ws)
    odo.update(5.0, ws)                        # 5 s gap: not integrated
    odo.update(4.0, ws)                        # time going backwards: not integrated
    assert odo.x == 0.0


def test_wrap():
    assert wrap(3 * math.pi) == pytest.approx(math.pi)
    assert wrap(-0.5) == pytest.approx(-0.5)


def test_results_csv_never_mixes_layouts(tmp_path):
    path = os.path.join(tmp_path, 'missions_v2.csv')
    row = {k: '1' for k in CSV_FIELDS}
    assert append_row(path, row) == path
    assert append_row(path, row) == path
    rows = list(csv.DictReader(open(path)))
    assert len(rows) == 2 and list(rows[0]) == CSV_FIELDS
    old = os.path.join(tmp_path, 'old.csv')
    with open(old, 'w') as f:
        f.write('wall_time,mode\n1,2\n')
    written = append_row(old, row)
    assert written.endswith('old_new.csv')
    assert open(old).read() == 'wall_time,mode\n1,2\n'
