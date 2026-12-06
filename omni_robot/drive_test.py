"""Open-loop drive test for drive_mode:=wheels (run with ONLY gazebo.launch.py, no Nav2).

  ros2 run omni_robot drive_test

Drives a fixed set of moves in the open aisle around the start point (forward/back, left/right,
diagonal, a full spin) with smooth (trapezoidal) speed profiles, and for every move compares:
  commanded   what the moves should have done
  truth       Gazebo's exact pose (/odom_gt)
  wheel odom  measured wheel speeds only (/wheel/odom)
  EKF         wheel odometry + IMU (/odom), what Nav2 and SLAM actually use
A move passes when
  physics:  the true motion is within 10 % of the command (open loop, so some wheel slip is
            normal) and a straight move drifts less than 5 cm sideways / 5 deg in heading;
  EKF:      the robot's own estimate (/odom) is within 3 cm and 2 deg of the truth.
The wheel-odometry error is reported for information: it shows the slip the gyro corrects.
"""
import csv
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter

from omni_robot.mission_metrics import wrap

ACCEL = 0.5          # m/s^2 and rad/s^2 for the speed ramps
# name, vx, vy, wz (cruise), duration at cruise (s)
MOVES = [
    ('forward 0.9 m', 0.3, 0.0, 0.0, 2.4),
    ('back 0.9 m', -0.3, 0.0, 0.0, 2.4),
    ('left 0.4 m', 0.0, 0.2, 0.0, 1.6),
    ('right 0.4 m', 0.0, -0.2, 0.0, 1.6),
    ('diagonal 0.42 m', 0.2, 0.2, 0.0, 1.1),
    ('diagonal back', -0.2, -0.2, 0.0, 1.1),
    ('spin 360 deg', 0.0, 0.0, 1.0, 2 * math.pi - 2.0),
]
OUT_CSV = os.path.expanduser('~/omni_ws/results/drive_test.csv')


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def ramp_profile(v, cruise_t, accel=ACCEL):
    """Trapezoid: returns (total time, speed(t), distance)."""
    t_r = abs(v) / accel
    total = 2 * t_r + cruise_t

    def speed(t):
        if t < t_r:
            return v * t / t_r
        if t < t_r + cruise_t:
            return v
        if t < total:
            return v * (total - t) / t_r
        return 0.0
    return total, speed, v * (t_r + cruise_t)


def in_frame(start, end):
    """Displacement end-start expressed in the start heading frame, plus heading change."""
    dx, dy = end[0] - start[0], end[1] - start[1]
    c, s = math.cos(start[2]), math.sin(start[2])
    return dx * c + dy * s, -dx * s + dy * c, wrap(end[2] - start[2])


class DriveTest(Node):
    def __init__(self):
        super().__init__('drive_test', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.poses = {'truth': None, 'wheel odom': None, 'EKF': None}
        for key, topic in (('truth', 'odom_gt'), ('wheel odom', 'wheel/odom'), ('EKF', 'odom')):
            self.create_subscription(Odometry, topic, self._cb(key), 20)

    def _cb(self, key):
        def f(msg):
            p = msg.pose.pose
            self.poses[key] = (p.position.x, p.position.y, yaw_of(p.orientation))
        return f

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def wait(self, seconds):
        t0 = self.now()
        while self.now() - t0 < seconds:
            rclpy.spin_once(self, timeout_sec=0.02)

    def run_move(self, vx, vy, wz, cruise_t):
        vmax = max(abs(vx), abs(vy), abs(wz))
        total, prof, _ = ramp_profile(vmax, cruise_t)
        t0 = self.now()
        while True:
            t = self.now() - t0
            if t >= total:
                break
            k = prof(t) / vmax
            msg = Twist()
            msg.linear.x, msg.linear.y, msg.angular.z = vx * k, vy * k, wz * k
            self.pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.02)
        self.pub.publish(Twist())
        self.wait(1.0)                    # settle
        ta = abs(vmax) / ACCEL
        f = ta + cruise_t                 # area of the trapezoid / vmax
        return vx * f, vy * f, wz * f


def main(args=None):
    rclpy.init(args=args)
    node = DriveTest()
    print('waiting for /odom_gt, /wheel/odom and /odom ...')
    deadline = time.time() + 30
    while time.time() < deadline and None in node.poses.values():
        rclpy.spin_once(node, timeout_sec=0.2)
    missing = [k for k, v in node.poses.items() if v is None]
    if missing:
        print('no data from: %s - is gazebo.launch.py running (drive_mode:=wheels)?'
              % ', '.join(missing))
        sys.exit(1)
    node.wait(2.0)

    rows, all_ok = [], True
    print('\n%-16s %-11s %8s %8s %8s   %s'
          % ('move', 'source', 'fwd cm', 'side cm', 'yaw deg', 'vs truth'))
    for name, vx, vy, wz, cruise_t in MOVES:
        start = dict(node.poses)
        cmd = node.run_move(vx, vy, wz, cruise_t)
        end = dict(node.poses)
        d = {k: in_frame(start[k], end[k]) for k in start}
        tr = d['truth']
        why = []
        cmd_dist = math.hypot(cmd[0], cmd[1])
        if cmd_dist > 0.01:
            true_dist = math.hypot(tr[0], tr[1])
            ux, uy = cmd[0] / cmd_dist, cmd[1] / cmd_dist
            drift = abs(-tr[0] * uy + tr[1] * ux)          # motion across the commanded direction
            if abs(true_dist - cmd_dist) > 0.10 * cmd_dist:
                why.append('distance off by %.0f %%' % (100 * (true_dist - cmd_dist) / cmd_dist))
            if drift >= 0.05:
                why.append('drifted %.1f cm sideways' % (100 * drift))
            if abs(math.degrees(tr[2])) >= 5:
                why.append('heading changed %.1f deg' % math.degrees(tr[2]))
        else:
            short = math.degrees(wrap(tr[2] - wrap(cmd[2])))
            if abs(short) > 0.10 * abs(math.degrees(cmd[2])):
                why.append('turned %.0f deg off' % short)
            if math.hypot(tr[0], tr[1]) >= 0.05:
                why.append('moved %.1f cm while spinning' % (100 * math.hypot(tr[0], tr[1])))
        ekf = d['EKF']
        ekf_pos = math.hypot(ekf[0] - tr[0], ekf[1] - tr[1])
        ekf_yaw = abs(math.degrees(wrap(ekf[2] - tr[2])))
        if ekf_pos >= 0.03 or ekf_yaw >= 2.0:
            why.append('EKF off by %.1f cm / %.1f deg' % (100 * ekf_pos, ekf_yaw))
        ok = not why
        all_ok &= ok
        print('%-16s %-11s %8.1f %8.1f %8.1f'
              % (name, 'commanded', cmd[0] * 100, cmd[1] * 100, math.degrees(wrap(cmd[2]))))
        for src in ('truth', 'wheel odom', 'EKF'):
            v = d[src]
            err = '' if src == 'truth' else '%.1f cm, %.1f deg' % (
                100 * math.hypot(v[0] - tr[0], v[1] - tr[1]),
                abs(math.degrees(wrap(v[2] - tr[2]))))
            print('%-16s %-11s %8.1f %8.1f %8.1f   %s'
                  % ('', src, v[0] * 100, v[1] * 100, math.degrees(v[2]), err))
        print('%-16s %s' % ('', 'PASS' if ok else 'FAIL: ' + '; '.join(why)))
        row = dict(move=name, ok=ok, why='; '.join(why),
                   cmd_fwd_cm=round(cmd[0] * 100, 1), cmd_side_cm=round(cmd[1] * 100, 1),
                   cmd_yaw_deg=round(math.degrees(wrap(cmd[2])), 1))
        for src in d:
            key = src.replace(' ', '_')
            row[key + '_fwd_cm'] = round(d[src][0] * 100, 2)
            row[key + '_side_cm'] = round(d[src][1] * 100, 2)
            row[key + '_yaw_deg'] = round(math.degrees(d[src][2]), 2)
        rows.append(row)

    os.makedirs(os.path.dirname(OUT_CSV), exist_ok=True)
    with open(OUT_CSV, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print('\nDRIVE TEST %s  (%d/%d moves passed)  -> %s' % (
        'PASSED' if all_ok else 'FAILED', sum(r['ok'] for r in rows), len(rows), OUT_CSV))
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    sys.exit(0 if all_ok else 1)


if __name__ == '__main__':
    main()
