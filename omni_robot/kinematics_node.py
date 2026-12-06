"""cmd_vel -> four wheel speeds, plus odometry.

Three ways to run it:
  use_sim:=False
      stand-alone demo for RViz (this node integrates the pose itself)
  use_sim:=True drive_mode:=wheels
      Gazebo moves the robot only through wheel-floor friction. This node sends wheel speed
      set-points and turns the MEASURED wheel speeds (/joint_states) into wheel odometry on
      /wheel/odom. The EKF fuses that with the IMU and owns /odom + odom->base_link.
  use_sim:=True drive_mode:=velocity
      old behaviour: Gazebo's VelocityControl moves the base and publishes a perfect /odom + /tf.
"""
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray
from tf2_ros import TransformBroadcaster

from omni_robot.kinematics import OmniKinematics, WheelOdometry

# wheel odometry noise used by the EKF: wheels slip, the gyro is trusted more for turning
WHEEL_TWIST_VAR = (1.0e-3, 1.0e-3, 2.5e-3)       # vx, vy (m/s)^2, wz (rad/s)^2


class KinematicsNode(Node):
    def __init__(self):
        super().__init__('kinematics_node')

        self.declare_parameter('wheel_radius', 0.05)
        self.declare_parameter('half_length', 0.15)
        self.declare_parameter('half_width', 0.15)
        # Pololu 37D 30:1 at 10.5 V reaches 28 rad/s; 19.6 = busiest wheel at 0.5 m/s + 1.5 rad/s
        # plus a 20 % reserve for the wheel speed loops (omni_cad/analysis/electrical.py)
        self.declare_parameter('max_wheel_speed', 19.6)
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('use_sim', False)
        self.declare_parameter('drive_mode', 'wheels')

        self.kin = OmniKinematics(
            self.get_parameter('wheel_radius').value,
            self.get_parameter('half_length').value,
            self.get_parameter('half_width').value,
        )
        self.max_w = self.get_parameter('max_wheel_speed').value
        self.timeout = self.get_parameter('cmd_timeout').value
        self.use_sim = self.get_parameter('use_sim').value
        self.drive_mode = self.get_parameter('drive_mode').value
        if self.drive_mode not in ('wheels', 'velocity'):
            raise ValueError("drive_mode must be 'wheels' or 'velocity'")

        self.cmd = (0.0, 0.0, 0.0)
        self.last_cmd_time = self.get_clock().now()
        self.x = 0.0
        self.y = 0.0
        self.th = 0.0
        self.dt = 0.02          # 50 Hz

        self.wheel_names = list(WheelOdometry.WHEEL_ORDER)
        self.wheel_angles = [0.0, 0.0, 0.0, 0.0]

        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.wheel_pub = self.create_publisher(Float64MultiArray, 'wheel_speeds', 10)

        if self.use_sim:
            self.wheel_cmd_pubs = [
                self.create_publisher(Float64, f'wheel_{n}_cmd', 10)
                for n in ('fl', 'fr', 'rl', 'rr')
            ]
            if self.drive_mode == 'velocity':
                self.odom_pub = self.create_publisher(Odometry, 'odom_ideal', 10)
                self.base_cmd_pub = self.create_publisher(Twist, 'base_cmd_vel', 10)
            else:
                self.wheel_odom = WheelOdometry(self.kin)
                self.wheel_odom_pub = self.create_publisher(Odometry, 'wheel/odom', 10)
                self.create_subscription(JointState, 'joint_states', self.on_joint_states, 50)
        else:
            self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
            self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
            self.tf_broadcaster = TransformBroadcaster(self)

        self.create_timer(self.dt, self.update)
        self.get_logger().info(
            f'kinematics_node started (use_sim={self.use_sim}, drive_mode={self.drive_mode}, '
            f'max_wheel_speed={self.max_w} rad/s)')

    def on_cmd(self, msg):
        self.cmd = (msg.linear.x, msg.linear.y, msg.angular.z)
        self.last_cmd_time = self.get_clock().now()

    # --------------------------------------------------------- wheel odometry (wheels mode)
    def on_joint_states(self, msg):
        ws = self.wheel_odom.wheel_speeds(msg.name, msg.velocity)
        if ws is None:
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.wheel_odom.update(t, ws)
        o = self.wheel_odom

        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = o.x
        odom.pose.pose.position.y = o.y
        odom.pose.pose.orientation.z = math.sin(o.th / 2.0)
        odom.pose.pose.orientation.w = math.cos(o.th / 2.0)
        odom.twist.twist.linear.x = o.vx
        odom.twist.twist.linear.y = o.vy
        odom.twist.twist.angular.z = o.w
        pc = [0.0] * 36
        pc[0] = pc[7] = 0.01
        pc[35] = 0.03
        pc[14] = pc[21] = pc[28] = 1e6         # z, roll, pitch: not measured
        odom.pose.covariance = pc
        tc = [0.0] * 36
        tc[0], tc[7], tc[35] = WHEEL_TWIST_VAR
        tc[14] = tc[21] = tc[28] = 1e6
        odom.twist.covariance = tc
        self.wheel_odom_pub.publish(odom)

    # ------------------------------------------------------------------ command loop
    def update(self):
        now = self.get_clock().now()
        age = (now - self.last_cmd_time).nanoseconds * 1e-9
        # safety: no recent command -> stop
        vx, vy, w = self.cmd if age < self.timeout else (0.0, 0.0, 0.0)

        # command -> wheel speeds (scaled to the motor limit, direction preserved)
        ws = self.kin.scale(self.kin.inverse(vx, vy, w), self.max_w)
        ws = [float(v) for v in ws]
        wheel_msg = Float64MultiArray()
        wheel_msg.data = ws
        self.wheel_pub.publish(wheel_msg)

        if self.use_sim:
            for pub, speed in zip(self.wheel_cmd_pubs, ws):
                pub.publish(Float64(data=speed))
            if self.drive_mode == 'wheels':
                return

        # wheel speeds -> achievable robot motion (after scaling) -> integrate pose
        vxb, vyb, wb = self.kin.forward(ws)
        c, s = math.cos(self.th), math.sin(self.th)
        self.x += (vxb * c - vyb * s) * self.dt
        self.y += (vxb * s + vyb * c) * self.dt
        self.th += wb * self.dt

        stamp = now.to_msg()
        qz = math.sin(self.th / 2.0)
        qw = math.cos(self.th / 2.0)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = vxb
        odom.twist.twist.linear.y = vyb
        odom.twist.twist.angular.z = wb
        self.odom_pub.publish(odom)

        if self.use_sim:
            # velocity mode: the achievable body velocity drives the base in Gazebo
            twist = Twist()
            twist.linear.x = float(vxb)
            twist.linear.y = float(vyb)
            twist.angular.z = float(wb)
            self.base_cmd_pub.publish(twist)
            return

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = 'odom'
        tf.child_frame_id = 'base_link'
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(tf)

        # wheel angles = integral of wheel speeds
        for i in range(4):
            self.wheel_angles[i] += ws[i] * self.dt
        js = JointState()
        js.header.stamp = stamp
        js.name = self.wheel_names
        js.position = list(self.wheel_angles)
        js.velocity = list(ws)
        self.joint_pub.publish(js)


def main(args=None):
    rclpy.init(args=args)
    node = KinematicsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
