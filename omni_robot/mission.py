"""Drive the robot to named warehouse markers through Nav2 and log how well it did.

  ros2 run omni_robot mission goto A
  ros2 run omni_robot mission deliver --rounds 2 --mode omni

Markers (map frame = world frame, because SLAM starts at the spawn pose):
  A, B = pickup (green)   C, D = drop-off (red)   H = home (start point)
Every marker faces +y (toward the shelf to its north), so the robot never needs to
turn between markers: an omnidirectional base just slides along the aisles.
"""
import argparse
import math
import os
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.utilities import remove_ros_args
from tf2_ros import Buffer, TransformListener

from omni_robot.mission_metrics import LegTracker, append_row, wrap

MARKERS = {
    'A': (-2.25, 2.1),
    'B': (2.25, 2.1),
    'C': (-2.25, -2.1),
    'D': (2.25, -2.1),
    'H': (0.0, 0.0),
}
FACING = math.pi / 2          # all markers face +y
LEG_TIMEOUT = 180.0           # wall-clock seconds before a trip counts as failed
# v2 adds ground-truth columns; the old missions.csv (velocity-mode runs) is left untouched
RESULTS_CSV = os.path.expanduser('~/omni_ws/results/missions_v2.csv')


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Mission(Node):
    def __init__(self, mode):
        super().__init__('mission', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.mode = mode
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tracker = LegTracker()
        # /odom_gt exists only in drive_mode:=wheels: Gazebo's exact pose, used for scoring.
        # The world frame equals the map frame because SLAM starts at the spawn pose (0, 0, 0).
        self.gt = None
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(Odometry, 'odom_gt', self.on_gt, 10)

    def on_odom(self, msg):
        if self.gt is not None:
            return                      # path and turning are measured on the true pose
        p = msg.pose.pose
        self.tracker.update(p.position.x, p.position.y,
                            yaw_from_quaternion(p.orientation))

    def on_gt(self, msg):
        p = msg.pose.pose
        self.gt = (p.position.x, p.position.y, yaw_from_quaternion(p.orientation))
        self.tracker.update(*self.gt)

    def pose_in_map(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        except Exception:
            return None
        tr = t.transform
        return tr.translation.x, tr.translation.y, yaw_from_quaternion(tr.rotation)

    def wait_ready(self):
        self.get_logger().info('waiting for Nav2 and the map->base_link transform ...')
        if not self.client.wait_for_server(timeout_sec=30.0):
            self.get_logger().error('navigate_to_pose not available - is nav2.launch.py running?')
            return False
        deadline = time.time() + 30.0
        while time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.2)
            if self.pose_in_map() is not None:
                return True
        self.get_logger().error('no map->base_link transform - is slam.launch.py running?')
        return False

    def pause(self, seconds):
        start = self.get_clock().now()
        while (self.get_clock().now() - start).nanoseconds * 1e-9 < seconds:
            rclpy.spin_once(self, timeout_sec=0.1)

    def go(self, name, label):
        x, y = MARKERS[name]
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        # no timestamp: an unstamped goal means "use the latest transform"
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(FACING / 2.0)
        goal.pose.pose.orientation.w = math.cos(FACING / 2.0)

        self.tracker.reset()
        t0 = self.get_clock().now()
        status = 'failed'

        send = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send, timeout_sec=10.0)
        handle = send.result()
        if handle is None or not handle.accepted:
            status = 'rejected'
        else:
            result = handle.get_result_async()
            rclpy.spin_until_future_complete(self, result, timeout_sec=LEG_TIMEOUT)
            if not result.done():
                handle.cancel_goal_async()
                self.pause(1.0)
                status = 'timeout'
            elif result.result().status == GoalStatus.STATUS_SUCCEEDED:
                status = 'succeeded'
            else:
                status = f'status_{result.result().status}'

        elapsed = (self.get_clock().now() - t0).nanoseconds * 1e-9
        pose = self.pose_in_map()
        pos_err = math.hypot(pose[0] - x, pose[1] - y) if pose else float('nan')
        yaw_err = abs(wrap(pose[2] - FACING)) if pose else float('nan')
        # where the robot really stopped (wheels mode) and how wrong its own belief was
        gt = self.gt
        nan = float('nan')
        true_pos = math.hypot(gt[0] - x, gt[1] - y) if gt else nan
        true_yaw = abs(wrap(gt[2] - FACING)) if gt else nan
        loc_err = math.hypot(gt[0] - pose[0], gt[1] - pose[1]) if (gt and pose) else nan

        row = {
            'wall_time': time.strftime('%Y-%m-%d %H:%M:%S'),
            'mode': self.mode,
            'leg': f'{label} {name}',
            'status': status,
            'time_s': round(elapsed, 1),
            'path_m': round(self.tracker.path, 2),
            'rotation_deg': round(math.degrees(self.tracker.rotation), 0),
            'pos_error_cm': round(pos_err * 100.0, 1),
            'yaw_error_deg': round(math.degrees(yaw_err), 1),
            'sim': 'wheels' if gt else 'velocity',
            'true_pos_error_cm': round(true_pos * 100.0, 1),
            'true_yaw_error_deg': round(math.degrees(true_yaw), 1),
            'localisation_error_cm': round(loc_err * 100.0, 1),
        }
        append_row(RESULTS_CSV, row)
        print(f"{row['leg']:>12}: {status:<10} | {row['time_s']:>6} s | path {row['path_m']} m"
              f" | turned {row['rotation_deg']:.0f} deg | position error {row['pos_error_cm']} cm"
              f" | heading error {row['yaw_error_deg']} deg"
              + (f" | TRUE error {row['true_pos_error_cm']} cm / {row['true_yaw_error_deg']} deg"
                 if gt else ''))
        return status == 'succeeded'

    def deliver(self, rounds):
        route = [('A', 'pickup'), ('C', 'dropoff'), ('B', 'pickup'), ('D', 'dropoff')]
        for r in range(rounds):
            print(f'--- round {r + 1} of {rounds} ({self.mode} mode) ---')
            for name, label in route:
                if not self.go(name, label):
                    print('Trip failed - stopping the mission.')
                    return False
                self.pause(2.0)          # time to "load" or "unload"
        print(f'All deliveries done. Results saved to {RESULTS_CSV}')
        return True


def build_parser():
    p = argparse.ArgumentParser(prog='mission', description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest='cmd', required=True)
    g = sub.add_parser('goto', help='drive to one marker')
    g.add_argument('marker', choices=sorted(MARKERS))
    d = sub.add_parser('deliver', help='run pickup -> drop-off trips (A->C, B->D)')
    d.add_argument('--rounds', type=int, default=1)
    for sp in (g, d):
        sp.add_argument('--mode', default='omni',
                        help='label for the log: omni or locked (match nav2.launch.py mode:=)')
    return p


def main(args=None):
    rclpy.init(args=args)
    argv = remove_ros_args(args)[1:] if args is not None else remove_ros_args()[1:]
    opts = build_parser().parse_args(argv)
    node = Mission(opts.mode)
    ok = False
    try:
        if node.wait_ready():
            if opts.cmd == 'goto':
                ok = node.go(opts.marker, 'goto')
            else:
                ok = node.deliver(opts.rounds)
    except KeyboardInterrupt:
        print('Interrupted.')
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
