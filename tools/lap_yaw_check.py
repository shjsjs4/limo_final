"""Record how much each yaw source says the robot turned while it drives laps (run on the LIMO).

    python3 lap_yaw_check.py [seconds] > /tmp/lap.log

One lap around a closed track ends at the same heading, so the yaw change over one lap
must be exactly +-360 deg. Compares:
  ekf    TF odom->base_link (EKF: wheel speed + IMU gyro yaw rate) - what AMCL and SLAM use
  imu    /imu angular_velocity.z integrated
  wheel  /odom from limo_base (Ackermann steering model, known to over-read turns)
  amcl   /amcl_pose (map frame)
Prints one line per second and a summary. It only listens; it does not move the robot.
"""
import math
import sys

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Unwrap:
    def __init__(self):
        self.last = None
        self.total = 0.0

    def add(self, yaw):
        if self.last is not None:
            self.total += wrap(yaw - self.last)
        self.last = yaw


class LapYaw(Node):
    def __init__(self, duration):
        super().__init__('lap_yaw_check')
        self.duration = duration
        self.ekf, self.wheel, self.amcl = Unwrap(), Unwrap(), Unwrap()
        self.imu = 0.0
        self.imu_t = None
        self.dist = 0.0
        self.last_xy = None
        self.amcl_xy = None
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.create_subscription(Imu, '/imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', lambda m: self.wheel.add(yaw_of(m.pose.pose.orientation)), 50)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl,
                                 QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.t0 = self.get_clock().now()
        self.create_timer(0.05, self.sample_ekf)
        self.create_timer(1.0, self.report)

    def on_imu(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.imu_t is not None and 0 < t - self.imu_t < 0.5:
            self.imu += m.angular_velocity.z * (t - self.imu_t)
        self.imu_t = t

    def on_amcl(self, m):
        self.amcl.add(yaw_of(m.pose.pose.orientation))
        self.amcl_xy = (m.pose.pose.position.x, m.pose.pose.position.y)

    def sample_ekf(self):
        try:
            tr = self.tf.lookup_transform('odom', 'base_link', Time()).transform
        except Exception:
            return
        self.ekf.add(yaw_of(tr.rotation))
        xy = (tr.translation.x, tr.translation.y)
        if self.last_xy is not None:
            self.dist += math.hypot(xy[0] - self.last_xy[0], xy[1] - self.last_xy[1])
        self.last_xy = xy

    def report(self):
        el = (self.get_clock().now() - self.t0).nanoseconds * 1e-9
        d = math.degrees
        ax = f'({self.amcl_xy[0]:+.2f},{self.amcl_xy[1]:+.2f})' if self.amcl_xy else '(-)'
        print(f'{el:5.0f}s dist {self.dist:6.2f} m | yaw ekf {d(self.ekf.total):+8.1f} imu {d(self.imu):+8.1f} '
              f'wheel {d(self.wheel.total):+8.1f} amcl {d(self.amcl.total):+8.1f} | amcl xy {ax}', flush=True)
        if el >= self.duration:
            print('\n== summary (one lap = +-360 deg)')
            for name, v in (('ekf', self.ekf.total), ('imu', self.imu), ('wheel', self.wheel.total),
                            ('amcl', self.amcl.total)):
                laps = d(v) / 360.0
                print(f'{name:5s} {d(v):+8.1f} deg = {laps:+.3f} laps')
            raise SystemExit


def main():
    rclpy.init()
    node = LapYaw(float(sys.argv[1]) if len(sys.argv) > 1 else 180.0)
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
