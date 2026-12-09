"""Check the wheel-odometry distance scale against the lidar (run on the LIMO). MOVES THE ROBOT.

    python3 odom_scale_test.py [speed m/s] [seconds]      (default 0.2 m/s for 3 s)

Point the robot straight at something that will not move (wall, box) 1.1 m or more away.
The robot drives straight ahead, then stops. The drop in the lidar distance straight ahead
and an ICP match of the whole scan before vs after give the true distance travelled; the script
compares them with the EKF odometry distance. ICP is the one to trust in a cluttered room.
Safety: it refuses to start if anything is closer than 1.1 m straight ahead, stops early if
anything gets within 0.35 m, and always sends zero velocity at the end (also on Ctrl+C).
"""
import math
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial import cKDTree
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

SPEED = float(sys.argv[1]) if len(sys.argv) > 1 else 0.2
DURATION = float(sys.argv[2]) if len(sys.argv) > 2 else 3.0
START_MIN = 1.1
STOP_AT = 0.35


def icp(src, dst, iters=40):
    """Rigid 2D transform (R, t) that moves points src onto dst (point-to-point ICP)."""
    tree = cKDTree(dst)
    R, t = np.eye(2), np.zeros(2)
    for _ in range(iters):
        moved = src @ R.T + t
        d, j = tree.query(moved)
        keep = d < max(0.3, np.percentile(d, 70))
        a, b = moved[keep], dst[j[keep]]
        ca, cb = a.mean(0), b.mean(0)
        U, _, Vt = np.linalg.svd((a - ca).T @ (b - cb))
        dR = (U @ Vt).T
        if np.linalg.det(dR) < 0:
            Vt[1] *= -1
            dR = (U @ Vt).T
        R, t = dR @ R, dR @ t + cb - dR @ ca
    return R, t, float(np.median(tree.query(src @ R.T + t)[0]))


class Test(Node):
    def __init__(self):
        super().__init__('odom_scale_test')
        self.scan = None
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.tf = Buffer()
        TransformListener(self.tf, self)

    def on_scan(self, m):
        self.scan = m

    def front(self, half_deg=3.0):
        m = self.scan
        r = np.array(m.ranges)
        a = m.angle_min + np.arange(len(r)) * m.angle_increment
        sel = (np.abs(a) <= math.radians(half_deg)) & np.isfinite(r) & (r > 0.05)
        return float(np.median(r[sel])) if sel.any() else float('nan')

    def points(self):
        m = self.scan
        r = np.array(m.ranges)
        a = m.angle_min + np.arange(len(r)) * m.angle_increment
        ok = np.isfinite(r) & (r > 0.15) & (r < 6.0)
        return np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)

    def front_avg(self, n=10):
        vals = []
        last = None
        while len(vals) < n:
            rclpy.spin_once(self, timeout_sec=0.2)
            if self.scan is not None and self.scan is not last:
                last = self.scan
                vals.append(self.front())
        return float(np.median(vals))

    def odom_xy(self):
        for _ in range(20):
            try:
                t = self.tf.lookup_transform('odom', 'base_link', Time()).transform.translation
                return t.x, t.y
            except Exception:
                rclpy.spin_once(self, timeout_sec=0.1)
        raise RuntimeError('no odom->base_link TF')

    def send(self, v):
        msg = Twist()
        msg.linear.x = float(v)
        self.cmd.publish(msg)


rclpy.init()
n = Test()
try:
    while n.scan is None:
        rclpy.spin_once(n, timeout_sec=0.1)
    others = n.count_publishers('/cmd_vel') - 1
    if others > 0:
        sys.exit(f'another node is publishing /cmd_vel ({others}); stop it first')
    d0 = n.front_avg()
    if not d0 >= START_MIN:
        sys.exit(f'front distance {d0:.2f} m < {START_MIN} m: not starting')
    x0, y0 = n.odom_xy()
    pts0 = n.points()
    print(f'start: front {d0:.3f} m, driving {SPEED} m/s for {DURATION} s', flush=True)
    t_end = time.time() + DURATION
    stopped_early = False
    while time.time() < t_end:
        n.send(SPEED)
        rclpy.spin_once(n, timeout_sec=0.05)
        if n.front() < STOP_AT:
            stopped_early = True
            break
    for _ in range(20):
        n.send(0.0)
        rclpy.spin_once(n, timeout_sec=0.05)
    time.sleep(1.0)
    d1 = n.front_avg()
    x1, y1 = n.odom_xy()
    pts1 = n.points()
    odo = math.hypot(x1 - x0, y1 - y0)
    lid = d0 - d1
    print(f'end: front {d1:.3f} m{" (stopped early)" if stopped_early else ""}')
    print(f'front-beam distance {lid:.3f} m, odometry distance {odo:.3f} m, odom/front = {odo / lid:.3f}')
    # after-scan points expressed in the before-scan frame = robot motion
    R, t, resid = icp(pts1, pts0)
    icp_d = float(np.hypot(*t))
    print(f'ICP: moved {icp_d:.3f} m (dx {t[0]:+.3f}, dy {t[1]:+.3f}), turned '
          f'{math.degrees(math.atan2(R[1, 0], R[0, 0])):+.1f} deg, median residual {resid * 100:.1f} cm')
    print(f'odom/ICP = {odo / icp_d:.3f}  (1.00 = wheel distance is right)')
finally:
    for _ in range(10):
        n.send(0.0)
        time.sleep(0.02)
    n.destroy_node()
    rclpy.try_shutdown()
