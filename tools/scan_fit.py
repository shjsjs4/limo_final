"""Check how well the live lidar scan lines up with a saved map, and fix the AMCL pose (run on the LIMO).

    python3 tools/scan_fit.py <map.yaml>            # score the current AMCL pose
    python3 tools/scan_fit.py <map.yaml> --fix      # find the best pose near the AMCL pose and send it to AMCL
    python3 tools/scan_fit.py <map.yaml> --search   # brute-force the best pose over the whole map (a hint only)

"fit" is the share of scan points that land within 0.10 m / 0.20 m of a wall in the map.
Above about 60% / 80% the localization is good; people and bags that are not in the map
pull it down, so stand more than 1 m away from the LIMO while this runs.

--fix: first click 2D Pose Estimate roughly (within about 0.5 m and 20 deg), then run this. It searches
around the AMCL pose (0.6 m / 25 deg, then 1.5 m / 45 deg if nothing fits), and only if the best pose fits
80% or more it publishes it on /initialpose, exactly like a 2D Pose Estimate click. It never moves the robot.
It searches only near the clicked pose because on a symmetric track the mirrored pose fits almost as well.
--search does not change anything on the robot.
"""
import math
import os
import sys
import time

import numpy as np
import yaml
from PIL import Image
from scipy import ndimage

LASER_X = 0.103     # base_link -> laser_link forward offset (limo_description URDF)
FIX_MIN_FIT = 0.80  # --fix sends a pose only if at least this share of points is within 0.10 m of a wall


class MapFit:
    def __init__(self, map_yaml):
        meta = yaml.safe_load(open(map_yaml))
        image = meta['image']
        if not os.path.isabs(image):
            image = os.path.join(os.path.dirname(os.path.abspath(map_yaml)), image)
        img = np.array(Image.open(image).convert('L'))
        if meta.get('negate', 0):
            img = 255 - img
        self.img = np.flipud(img)
        self.res = meta['resolution']
        self.ox, self.oy = meta['origin'][0], meta['origin'][1]
        self.dist = ndimage.distance_transform_edt(self.img >= 50) * self.res   # distance to the nearest wall cell
        self.lx = self.ly = np.zeros(0)

    def set_scan(self, ranges, angle_min, angle_increment):
        r = np.asarray(ranges, dtype=float)
        a = angle_min + np.arange(len(r)) * angle_increment
        ok = np.isfinite(r) & (r > 0.15) & (r < 8.0)
        self.lx, self.ly = LASER_X + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])

    def wall_dist(self, x0, y0, yaw):
        x = x0 + self.lx * math.cos(yaw) - self.ly * math.sin(yaw)
        y = y0 + self.lx * math.sin(yaw) + self.ly * math.cos(yaw)
        i, j = ((y - self.oy) / self.res).astype(int), ((x - self.ox) / self.res).astype(int)
        inside = (i >= 0) & (i < self.dist.shape[0]) & (j >= 0) & (j < self.dist.shape[1])
        d = np.full(len(x), np.inf)
        d[inside] = self.dist[i[inside], j[inside]]
        return d

    def fit(self, x0, y0, yaw):
        """(share within 0.10 m, share within 0.20 m, median distance)"""
        d = self.wall_dist(x0, y0, yaw)
        return np.mean(d < 0.10), np.mean(d < 0.20), float(np.median(d))

    def refine(self, x0, y0, yaw0, radius, max_turn_deg):
        """Best pose near (x0, y0, yaw0): coarse grid, then a fine grid around the coarse best."""
        best = (-1.0, x0, y0, yaw0)
        for step, turn_step, rad, turn in ((0.10, math.radians(3), radius, math.radians(max_turn_deg)),
                                           (0.02, math.radians(1), 0.10, math.radians(4))):
            cx, cy, cyaw = best[1], best[2], best[3]
            for dyaw in np.arange(-turn, turn + 1e-9, turn_step):
                for dx in np.arange(-rad, rad + 1e-9, step):
                    for dy in np.arange(-rad, rad + 1e-9, step):
                        if math.hypot(dx, dy) > rad + 1e-9:
                            continue
                        sc = np.mean(self.wall_dist(cx + dx, cy + dy, cyaw + dyaw) < 0.10)
                        if sc > best[0]:
                            best = (sc, cx + dx, cy + dy, cyaw + dyaw)
        return best

    def search_all(self):
        free = self.img > 210
        best = []
        for yaw in np.radians(np.arange(-180, 180, 4)):
            for x0 in np.arange(self.ox, self.ox + (self.img.shape[1] - 1) * self.res, 0.15):
                for y0 in np.arange(self.oy, self.oy + (self.img.shape[0] - 1) * self.res, 0.15):
                    if free[int((y0 - self.oy) / self.res), int((x0 - self.ox) / self.res)]:
                        best.append((np.mean(self.wall_dist(x0, y0, yaw) < 0.10), x0, y0, yaw))
        best.sort(reverse=True)
        return best[:5]


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def main():
    if len(sys.argv) < 2 or not sys.argv[1].endswith('.yaml'):
        sys.exit(__doc__)
    fix, search = '--fix' in sys.argv, '--search' in sys.argv
    mf = MapFit(sys.argv[1])

    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    class Listener(Node):
        def __init__(self):
            super().__init__('scan_fit')
            self.scan = None
            self.pose = None
            self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
            self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_pose,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

        def on_scan(self, m):
            self.scan = m

        def on_pose(self, m):
            self.pose = m

        def spin_for(self, seconds, until=lambda: False):
            end = time.time() + seconds
            while time.time() < end and not until():
                rclpy.spin_once(self, timeout_sec=0.1)

    rclpy.init()
    node = Listener()
    node.spin_for(20, lambda: node.scan is not None and (node.pose is not None or search))
    if node.scan is None:
        sys.exit('no /scan received (is bringup running? same ROS_LOCALHOST_ONLY in every terminal?)')
    s = node.scan
    mf.set_scan(s.ranges, s.angle_min, s.angle_increment)

    pose = None
    if node.pose:
        p = node.pose.pose.pose
        pose = (p.position.x, p.position.y, yaw_of(p.orientation))
        c = node.pose.pose.covariance
        f1, f2, med = mf.fit(*pose)
        print(f'AMCL pose x={pose[0]:.2f} y={pose[1]:.2f} yaw={math.degrees(pose[2]):.1f} deg, '
              f'std x={math.sqrt(c[0]):.2f} m y={math.sqrt(c[7]):.2f} m yaw={math.degrees(math.sqrt(c[35])):.1f} deg')
        print(f'fit: {len(mf.lx)} points, within 0.10 m {f1 * 100:.0f}%, within 0.20 m {f2 * 100:.0f}%, '
              f'median {med:.2f} m')
    else:
        print('no /amcl_pose (is localization running? click 2D Pose Estimate once)')

    if fix:
        if pose is None:
            sys.exit('--fix needs an AMCL pose: start localization and click 2D Pose Estimate roughly first')
        best = None
        for radius, turn in ((0.6, 25), (1.5, 45)):
            t0 = time.time()
            best = mf.refine(*pose, radius, turn)
            print(f'best within {radius} m / {turn} deg: fit {best[0] * 100:.0f}%  x={best[1]:+.2f} '
                  f'y={best[2]:+.2f} yaw={math.degrees(best[3]):+.0f} deg  ({time.time() - t0:.0f} s)')
            if best[0] >= FIX_MIN_FIT:
                break
        if best[0] < FIX_MIN_FIT:
            sys.exit(f'NOT SENT: nothing near the clicked pose fits {FIX_MIN_FIT * 100:.0f}%. Step away from the LIMO, '
                     'click 2D Pose Estimate again closer to the real pose, and run this again.')
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        m.pose.pose.position.x, m.pose.pose.position.y = best[1], best[2]
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(best[3] / 2), math.cos(best[3] / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.1 ** 2
        cov[35] = math.radians(5) ** 2
        m.pose.covariance = cov
        node.spin_for(10, lambda: node.pub.get_subscription_count() > 0)
        if node.pub.get_subscription_count() == 0:
            sys.exit('NOT SENT: AMCL is not subscribed to /initialpose (is localization running?)')
        m.header.stamp = node.get_clock().now().to_msg()
        node.pub.publish(m)
        print(f'SENT /initialpose x={best[1]:+.2f} y={best[2]:+.2f} yaw={math.degrees(best[3]):+.0f} deg')
        # check: wait for AMCL to report the new pose, then score it with a fresh scan
        node.pose = None
        node.spin_for(3)
        node.spin_for(5, lambda: node.pose is not None)
        if node.pose:
            p = node.pose.pose.pose
            pose = (p.position.x, p.position.y, yaw_of(p.orientation))
            mf.set_scan(node.scan.ranges, node.scan.angle_min, node.scan.angle_increment)
            f1, f2, _ = mf.fit(*pose)
            print(f'AMCL now x={pose[0]:.2f} y={pose[1]:.2f} yaw={math.degrees(pose[2]):.1f} deg, '
                  f'fit {f1 * 100:.0f}% / {f2 * 100:.0f}%  -> check in RViz that the red scan lies on the walls')

    if search:
        print('best poses over the whole map:')
        for sc, x0, y0, yaw in mf.search_all():
            print(f'  fit {sc * 100:3.0f}%  x={x0:+.2f} y={y0:+.2f} yaw={math.degrees(yaw):+.0f} deg')


if __name__ == '__main__':
    main()
