"""Check how well the live lidar scan lines up with a saved map (run on the LIMO).

    python3 scan_fit.py <map.yaml>            # score the current AMCL pose
    python3 scan_fit.py <map.yaml> --search   # also brute-force the best pose over the whole map

"fit" is the share of scan points that land within 0.10 m / 0.20 m of a wall in the map.
Above about 60% / 80% the localization is good; people and bags that are not in the map
pull it down. --search takes about 20 s on the Jetson and is a hint for 2D Pose Estimate
when AMCL is lost. It does not change anything on the robot.
"""
import math
import sys

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped
from PIL import Image
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from scipy import ndimage
from sensor_msgs.msg import LaserScan

LASER_X = 0.103     # base_link -> laser_link forward offset (limo_description URDF)

map_yaml = sys.argv[1]
search = '--search' in sys.argv
meta = yaml.safe_load(open(map_yaml))
img = np.flipud(np.array(Image.open(map_yaml.rsplit('/', 1)[0] + '/' + meta['image'])))
res, (ox, oy, _) = meta['resolution'], meta['origin']
dist = ndimage.distance_transform_edt(img >= 50) * res   # distance to the nearest wall cell


class Listener(Node):
    def __init__(self):
        super().__init__('scan_fit')
        self.scan = None
        self.pose = None
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_pose,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_scan(self, m):
        self.scan = m

    def on_pose(self, m):
        self.pose = m


rclpy.init()
node = Listener()
for _ in range(100):
    rclpy.spin_once(node, timeout_sec=0.1)
    if node.scan and (node.pose or search):
        break
if node.scan is None:
    sys.exit('no /scan received')

s = node.scan
r = np.array(s.ranges)
a = s.angle_min + np.arange(len(r)) * s.angle_increment
ok = np.isfinite(r) & (r > 0.15) & (r < 8.0)
lx, ly = LASER_X + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])


def wall_dist(x0, y0, yaw):
    x = x0 + lx * math.cos(yaw) - ly * math.sin(yaw)
    y = y0 + lx * math.sin(yaw) + ly * math.cos(yaw)
    i, j = ((y - oy) / res).astype(int), ((x - ox) / res).astype(int)
    inside = (i >= 0) & (i < dist.shape[0]) & (j >= 0) & (j < dist.shape[1])
    d = np.full(len(x), np.inf)
    d[inside] = dist[i[inside], j[inside]]
    return d


if node.pose:
    p = node.pose.pose.pose
    q = p.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
    c = node.pose.pose.covariance
    d = wall_dist(p.position.x, p.position.y, yaw)
    print(f'AMCL pose x={p.position.x:.2f} y={p.position.y:.2f} yaw={math.degrees(yaw):.1f} deg, '
          f'std x={math.sqrt(c[0]):.2f} m y={math.sqrt(c[7]):.2f} m yaw={math.degrees(math.sqrt(c[35])):.1f} deg')
    print(f'fit: {len(d)} points, within 0.10 m {np.mean(d < 0.10) * 100:.0f}%, '
          f'within 0.20 m {np.mean(d < 0.20) * 100:.0f}%, median {np.median(d):.2f} m')
else:
    print('no /amcl_pose (is localization running?)')

if search:
    free = img > 210
    best = []
    for yaw in np.radians(np.arange(-180, 180, 4)):
        for x0 in np.arange(ox, ox + (img.shape[1] - 1) * res, 0.15):
            for y0 in np.arange(oy, oy + (img.shape[0] - 1) * res, 0.15):
                if free[int((y0 - oy) / res), int((x0 - ox) / res)]:
                    best.append((np.mean(wall_dist(x0, y0, yaw) < 0.10), x0, y0, math.degrees(yaw)))
    best.sort(reverse=True)
    print('best poses over the whole map:')
    for sc, x0, y0, yd in best[:5]:
        print(f'  fit {sc * 100:3.0f}%  x={x0:+.2f} y={y0:+.2f} yaw={yd:+.0f} deg')
