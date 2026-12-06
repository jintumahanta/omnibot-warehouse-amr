"""Autonomous exploration: map an unknown warehouse with no help.

  ros2 run omni_robot explore             # with gazebo.launch.py, slam.launch.py, nav2.launch.py
  ros2 run omni_robot explore --time-limit 600 --no-return

Loop: read SLAM's /map -> find frontiers (free cells next to unknown) -> send the best one to
Nav2 -> while driving, drop the goal as soon as its frontier has been seen -> repeat until none is
left. Then drive home, save the map (PGM + YAML, Nav2 format) and score it against the true floor
plan in the world file: coverage, wrongly-free cells, wall position error.
"""
import argparse
import csv
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from tf2_ros import Buffer, TransformListener

from omni_robot.frontier import FrontierPlanner, OCC, fill_speckle, frontier_mask, map_stats
from omni_robot.warehouse_truth import obstacles_from_sdf, score_map

GOAL_TIMEOUT = 90.0        # s (sim time) before a goal counts as failed
CHECK_PERIOD = 1.0         # s between "is my frontier still there?" checks


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Explorer(Node):
    def __init__(self):
        super().__init__('explorer', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.map = None
        self.map_count = 0
        self.create_subscription(OccupancyGrid, 'map', self.on_map, qos)
        self.gt_path, self.gt_last = 0.0, None
        self.create_subscription(Odometry, 'odom_gt', self.on_gt, 10)

    def on_map(self, msg):
        g = np.array(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
        o = msg.info.origin.position
        self.map = (g, msg.info.resolution, (o.x, o.y))
        self.map_count += 1

    def on_gt(self, msg):
        p = msg.pose.pose.position
        if self.gt_last is not None:
            self.gt_path += math.hypot(p.x - self.gt_last[0], p.y - self.gt_last[1])
        self.gt_last = (p.x, p.y)

    def t(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def spin_for(self, seconds):
        t0 = self.t()
        while self.t() - t0 < seconds:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_new_map(self, timeout=5.0):
        """SLAM republishes /map every few seconds: never plan twice on the same old map."""
        n, t0 = self.map_count, self.t()
        while self.map_count == n and self.t() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)

    def pose(self):
        try:
            tr = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time()).transform
        except Exception:
            return None
        return tr.translation.x, tr.translation.y, yaw_of(tr.rotation)

    def send(self, x, y, yaw):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        fut = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        h = fut.result()
        return h if h is not None and h.accepted else None

    def frontier_still_there(self, centre, min_cells):
        g, res, org = self.map
        mask = frontier_mask(fill_speckle(g))
        c = int((centre[0] - org[0]) / res)
        r = int((centre[1] - org[1]) / res)
        w = int(0.6 / res)
        sub = mask[max(0, r - w):r + w + 1, max(0, c - w):c + w + 1]
        return int(sub.sum()) >= min_cells


def save_map(grid, res, origin, folder):
    img = np.full(grid.shape, 205, np.uint8)
    img[(grid >= 0) & (grid < 25)] = 254
    img[grid >= 65] = 0
    with open(os.path.join(folder, 'map.pgm'), 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % (grid.shape[1], grid.shape[0]))
        f.write(np.flipud(img).tobytes())             # PGM rows go top-down
    with open(os.path.join(folder, 'map.yaml'), 'w') as f:
        f.write('image: map.pgm\nmode: trinary\nresolution: %.3f\norigin: [%.3f, %.3f, 0.0]\n'
                'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n'
                % (res, origin[0], origin[1]))


def main(args=None):
    rclpy.init(args=args)
    argv = remove_ros_args(args)[1:] if args is not None else remove_ros_args()[1:]
    ap = argparse.ArgumentParser(prog='explore', description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--time-limit', type=float, default=900.0, help='seconds of simulated time')
    ap.add_argument('--no-return', action='store_true', help='do not drive home at the end')
    ap.add_argument('--world', default='warehouse', help='world file used to score the map')
    opts = ap.parse_args(argv)

    node = Explorer()
    planner = FrontierPlanner()
    min_cells = 4
    folder = os.path.expanduser('~/omni_ws/results/exploration_' + time.strftime('%Y%m%d_%H%M%S'))
    os.makedirs(folder, exist_ok=True)
    log = open(os.path.join(folder, 'progress.csv'), 'w', newline='')
    w = csv.writer(log)
    w.writerow(['t_s', 'event', 'goal_x', 'goal_y', 'frontiers', 'known_m2', 'free_m2',
                'path_m'])

    print('waiting for Nav2, /map and the map->base_link transform ...')
    if not node.client.wait_for_server(timeout_sec=60.0):
        print('navigate_to_pose not available - is nav2.launch.py running?')
        sys.exit(1)
    deadline = time.time() + 60
    while time.time() < deadline and (node.map is None or node.pose() is None):
        rclpy.spin_once(node, timeout_sec=0.2)
    if node.map is None or node.pose() is None:
        print('no /map or no map->base_link - is slam.launch.py running?')
        sys.exit(1)

    t0 = node.t()
    n_goals, n_failed, status = 0, 0, 'time limit reached'
    empty_since, unreachable_since = None, None
    last_goal, last_pose = None, None

    def row(event, goal=(float('nan'), float('nan')), nf=0):
        st = map_stats(node.map[0], node.map[1])
        w.writerow([round(node.t() - t0, 1), event, round(goal[0], 2), round(goal[1], 2), nf,
                    round(st['known_m2'], 2), round(st['free_m2'], 2), round(node.gt_path, 2)])
        log.flush()
        return st

    while node.t() - t0 < opts.time_limit:
        g, res, org = node.map
        p = node.pose()
        goal, info = planner.plan(g, res, org, (p[0], p[1]))
        now = node.t()
        if goal is None:
            # "done" only after several fresh maps over >= 10 s agree, and never before the robot
            # has tried a goal or seen a sizeable area (an early SLAM map can look closed)
            if info['reason'] == 'done':
                unreachable_since = None
                empty_since = now if empty_since is None else empty_since
                known = map_stats(g, res)['known_m2']
                if now - empty_since >= 10.0 and (n_goals > 0 or known >= 40.0):
                    status = 'no frontiers left'
                    break
            else:
                empty_since = None
                unreachable_since = now if unreachable_since is None else unreachable_since
                if now - unreachable_since >= 60.0:
                    status = 'frontiers left but none reachable'
                    break
            node.wait_new_map()
            continue
        empty_since = unreachable_since = None
        # same goal again without getting anywhere: give up on it
        if last_goal is not None \
                and math.hypot(goal[0] - last_goal[0], goal[1] - last_goal[1]) < 0.3 \
                and math.hypot(p[0] - last_pose[0], p[1] - last_pose[1]) < 0.10:
            planner.fail(goal)
            row('no progress', goal)
            last_goal = None
            continue
        last_goal, last_pose = goal, (p[0], p[1])
        n_goals += 1
        st = row('goal', goal, info['frontiers'])
        print('[%5.0f s] goal %d -> (%.2f, %.2f)  frontier %.1f m, %d frontiers left, '
              'mapped %.0f m2' % (node.t() - t0, n_goals, goal[0], goal[1], info['frontier_m'],
                                  info['frontiers'], st['known_m2']))
        handle = node.send(goal[0], goal[1], p[2])
        if handle is None:
            planner.fail(goal)
            n_failed += 1
            row('rejected', goal)
            node.wait_new_map()
            continue
        result = handle.get_result_async()
        tg, last_check, outcome = node.t(), node.t(), None
        while not result.done():
            rclpy.spin_once(node, timeout_sec=0.05)
            now = node.t()
            if now - last_check >= CHECK_PERIOD:
                last_check = now
                if not node.frontier_still_there(info['frontier_centre'], min_cells):
                    outcome = 'seen'                 # mapped on the way: no need to arrive
                    break
            if now - tg > GOAL_TIMEOUT:
                outcome = 'timeout'
                break
        if outcome is not None:
            handle.cancel_goal_async()
            node.spin_for(0.5)
        elif result.result().status != GoalStatus.STATUS_SUCCEEDED:
            outcome = 'failed'
        else:
            outcome = 'reached'
        if outcome in ('timeout', 'failed'):
            planner.fail(goal)
            n_failed += 1
        row(outcome, goal)
        node.wait_new_map()

    explore_time = node.t() - t0
    explore_path = node.gt_path
    print('\nexploration finished: %s after %.0f s, %d goals (%d failed)'
          % (status, explore_time, n_goals, n_failed))

    if not opts.no_return:
        print('driving home ...')
        h = node.send(0.0, 0.0, math.pi / 2)
        if h is not None:
            r = h.get_result_async()
            rclpy.spin_until_future_complete(node, r, timeout_sec=120.0)
        row('home')

    g, res, org = node.map
    save_map(g, res, org, folder)
    world = os.path.join(get_package_share_directory('omni_robot'), 'worlds',
                         opts.world + '.sdf')
    score = score_map(g, res, org, obstacles_from_sdf(world))
    summary = dict(status=status, explore_time_s=round(explore_time, 1),
                   explore_path_m=round(explore_path, 2), goals=n_goals, failed_goals=n_failed,
                   **{k: round(v, 4) for k, v in score.items()})
    with open(os.path.join(folder, 'summary.json'), 'w') as f:
        json.dump(summary, f, indent=2)
    log.close()
    print('\nMAP SCORE (against the world file)')
    print('  free floor mapped      %5.1f %%' % (100 * score['coverage']))
    print('  obstacle outline seen  %5.1f %%' % (100 * score['outline_seen']))
    print('  wrongly marked free    %5.2f %%' % (100 * score['false_free']))
    print('  wall position error    mean %.1f cm, 95 %% within %.1f cm'
          % (100 * score['wall_error_mean_m'], 100 * score['wall_error_p95_m']))
    print('  time %.0f s, path %.1f m' % (explore_time, explore_path))
    print('\nsaved in %s' % folder)
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        img = np.full(g.shape + (3,), 0.62)
        img[(g >= 0) & (g < OCC)] = 1.0
        img[g >= OCC] = 0.0
        ext = (org[0], org[0] + g.shape[1] * res, org[1], org[1] + g.shape[0] * res)
        plt.figure(figsize=(9, 6.5))
        plt.imshow(img, origin='lower', extent=ext)
        for o in obstacles_from_sdf(world):
            _, cx, cy, sx, sy, _ = o
            plt.gca().add_patch(plt.Rectangle((cx - sx / 2, cy - sy / 2), sx, sy, fill=False,
                                              ec='red', lw=0.8))
        plt.title('Explored map (red = true walls and shelves from the world file)\n'
                  'coverage %.1f %%, wall error %.1f cm (mean)'
                  % (100 * score['coverage'], 100 * score['wall_error_mean_m']))
        plt.savefig(os.path.join(folder, 'map_vs_truth.png'), dpi=110, bbox_inches='tight')
    except Exception as e:
        print('(no picture: %s)' % e)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
