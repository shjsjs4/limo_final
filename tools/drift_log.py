"""Find out whether AMCL or the odometry is the one drifting while the robot drives (run on the LIMO).

    python3 drift_log.py <map.yaml> [seconds] > ~/drift.log      (default 300 s)

Start it right after a good 2D Pose Estimate, while the robot is still standing. At the start the
AMCL pose is taken as truth and frozen into a fixed map->odom transform, so afterwards
    dr    = that fixed transform * odom->base_link    (odometry only, no lidar corrections)
    amcl  = live map->base_link from AMCL
    best  = local search (+-0.3 m, +-10 deg) around dr for the pose whose scan fits the map best
Every 5 s it prints all three poses and their fit (share of scan points within 0.10 m of a wall),
and every 30 s the mean fit so far. "best" is noisy where the room has many unmapped objects
(it can jump 0.3 m / 6 deg between scans), so trust the mean fits over a whole lap more.
If dr keeps fitting well while amcl drifts away from best, AMCL is the problem; if dr drifts too,
the odometry is. It only listens; it does not move the robot.
"""
import math
import sys
import time

import numpy as np
import rclpy
import yaml
from PIL import Image
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy import ndimage
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

LASER_X = 0.103
map_yaml = sys.argv[1]
DURATION = float(sys.argv[2]) if len(sys.argv) > 2 else 300.0
meta = yaml.safe_load(open(map_yaml))
img = np.flipud(np.array(Image.open(map_yaml.rsplit('/', 1)[0] + '/' + meta['image'])))
res, (ox, oy, _) = meta['resolution'], meta['origin']
dist = ndimage.distance_transform_edt(img >= 50) * res


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def compose(a, b):
    """Pose a (x, y, yaw) followed by pose b expressed in a's frame."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def fit(pose, lx, ly):
    x0, y0, yaw = pose
    x = x0 + lx * math.cos(yaw) - ly * math.sin(yaw)
    y = y0 + lx * math.sin(yaw) + ly * math.cos(yaw)
    i, j = ((y - oy) / res).astype(int), ((x - ox) / res).astype(int)
    ins = (i >= 0) & (i < dist.shape[0]) & (j >= 0) & (j < dist.shape[1])
    d = np.full(len(x), np.inf)
    d[ins] = dist[i[ins], j[ins]]
    return float(np.mean(d < 0.10))


def local_best(pose, lx, ly):
    best = (-1.0, pose)
    for dyaw in np.radians(np.arange(-10, 10.01, 1.0)):
        for dx in np.arange(-0.3, 0.301, 0.05):
            for dy in np.arange(-0.3, 0.301, 0.05):
                p = (pose[0] + dx, pose[1] + dy, pose[2] + dyaw)
                f = fit(p, lx, ly)
                if f > best[0]:
                    best = (f, p)
    return best


rclpy.init()
node = rclpy.create_node('drift_log')
scan = [None]
node.create_subscription(LaserScan, '/scan', lambda m: scan.__setitem__(0, m), qos_profile_sensor_data)
tf = Buffer()
TransformListener(tf, node)


def lookup(parent, child):
    t = tf.lookup_transform(parent, child, Time()).transform
    return (t.translation.x, t.translation.y, yaw_of(t.rotation))


def spin_for(sec):
    end = time.time() + sec
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def fmt(p):
    return f'({p[0]:+.2f},{p[1]:+.2f},{math.degrees(p[2]):+6.1f})'


spin_for(2.0)
while True:
    try:
        map_odom0 = compose(lookup('map', 'base_link'), inverse(lookup('odom', 'base_link')))
        break
    except Exception:
        spin_for(0.5)
print(f'frozen map->odom {fmt(map_odom0)}', flush=True)
t0 = time.time()
dist_odom, last = 0.0, None
rows = []
while time.time() - t0 < DURATION:
    spin_for(5.0)
    try:
        odom = lookup('odom', 'base_link')
        amcl = lookup('map', 'base_link')
    except Exception:
        continue
    if last is not None:
        dist_odom += math.hypot(odom[0] - last[0], odom[1] - last[1])
    last = odom
    m = scan[0]
    r = np.array(m.ranges)
    a = m.angle_min + np.arange(len(r)) * m.angle_increment
    ok = np.isfinite(r) & (r > 0.15) & (r < 8.0)
    lx, ly = LASER_X + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
    dr = compose(map_odom0, odom)
    fb, best = local_best(dr, lx, ly)
    rows.append((math.degrees(amcl[2] - best[2]), math.degrees(dr[2] - best[2]),
                 fit(amcl, lx, ly), fit(dr, lx, ly), fb))
    print(f'{time.time() - t0:4.0f}s odom {dist_odom:5.1f} m | amcl {fmt(amcl)} fit {fit(amcl, lx, ly) * 100:3.0f}% '
          f'| dr {fmt(dr)} fit {fit(dr, lx, ly) * 100:3.0f}% | best {fmt(best)} fit {fb * 100:3.0f}% '
          f'| yaw err amcl {wrap_deg(rows[-1][0]):+5.1f} dr {wrap_deg(rows[-1][1]):+5.1f}', flush=True)
    if len(rows) % 6 == 0:   # running summary every 30 s, so a Ctrl+C or kill still leaves one
        f = np.array([r[2:] for r in rows])
        print(f'== mean fit so far: amcl {f[:, 0].mean() * 100:.0f}%  dr {f[:, 1].mean() * 100:.0f}%  '
              f'best {f[:, 2].mean() * 100:.0f}%', flush=True)
print('done', flush=True)
node.destroy_node()
rclpy.try_shutdown()
