"""Backup global path: click points around the track in RViz and save them as a smooth loop (run on the LIMO).

Use this only when tools/make_global_path.sh cannot make a path from the given map.

    python3 tools/click_path.py [maps/<map>.yaml]

1. Run bringup and localization first, so RViz shows the map (exam.rviz has the Publish Point tool).
2. In RViz pick "Publish Point" and click points along the MIDDLE of the track, in the order the LIMO should
   drive, one lap, about every 1-2 m (more points in the turns). The tool stays selected, so just keep
   clicking. The clicks show up as a magenta line (Click Path).
3. In this terminal: Enter = done (close the loop, smooth it and save), u = undo the last point,
   c = clear all, q = quit without saving.

It saves src/Raceline-Optimization/outputs/click_path/traj_race_cl.csv, the newest path, so
`ros2 launch my_limo_planner drive.launch.py` follows it in the clicked order with the default direction.
With the map .yaml it also warns where the path passes closer than 0.25 m to a wall.
It never moves the robot.
"""
import math
import os
import sys
import threading

import numpy as np
from scipy.interpolate import splev, splprep

STEP = 0.10              # spacing of the saved path points (m)
MIN_RADIUS = 0.54        # LIMO full-lock turn radius (m)
WALL_WARN = 0.25         # warn when the path is closer than this to a wall (m)
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(REPO, 'src', 'Raceline-Optimization', 'outputs', 'click_path', 'traj_race_cl.csv')


def make_loop(clicks, step=STEP):
    """Closed smooth loop through the clicked points, resampled every `step` m, in the clicked order."""
    p = np.asarray(clicks, dtype=float)
    keep = np.r_[True, np.hypot(*np.diff(p, axis=0).T) > 0.05]      # drop double clicks
    p = p[keep]
    if len(p) > 1 and math.hypot(*(p[-1] - p[0])) < 0.05:
        p = p[:-1]
    if len(p) < 4:
        raise ValueError(f'need at least 4 different points, have {len(p)}')
    closed = np.vstack([p, p[:1]])
    tck, _ = splprep(closed.T, s=len(p) * 0.03 ** 2, per=True, k=3)
    fine = np.array(splev(np.linspace(0, 1, 4000, endpoint=False), tck)).T
    seg = np.hypot(*np.diff(np.vstack([fine, fine[:1]]), axis=0).T)
    s = np.r_[0, np.cumsum(seg)]
    length = s[-1]
    n = max(int(round(length / step)), 8)
    u = np.interp(np.linspace(0, length, n, endpoint=False), s, np.linspace(0, 1, len(s)))
    return np.array(splev(u, tck)).T, length


def turn_radii(xy):
    a, b, c = np.roll(xy, 1, 0), xy, np.roll(xy, -1, 0)
    sides = np.hypot(*(b - a).T) * np.hypot(*(c - b).T) * np.hypot(*(a - c).T)
    area2 = np.abs((b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (b[:, 1] - a[:, 1]) * (c[:, 0] - a[:, 0]))
    return sides / np.maximum(2 * area2, 1e-12)


def wall_clearance(xy, map_yaml):
    import yaml
    from PIL import Image
    from scipy import ndimage
    meta = yaml.safe_load(open(map_yaml))
    image = meta['image']
    if not os.path.isabs(image):
        image = os.path.join(os.path.dirname(os.path.abspath(map_yaml)), image)
    img = np.flipud(np.array(Image.open(image).convert('L')))
    if meta.get('negate', 0):
        img = 255 - img
    res, ox, oy = meta['resolution'], meta['origin'][0], meta['origin'][1]
    dist = ndimage.distance_transform_edt(img > 210) * res     # unknown and walls count as walls
    i = np.clip(((xy[:, 1] - oy) / res).astype(int), 0, img.shape[0] - 1)
    j = np.clip(((xy[:, 0] - ox) / res).astype(int), 0, img.shape[1] - 1)
    return dist[i, j]


def save(xy):
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    # drive.launch.py's default direction (-1) walks the CSV backwards, so store it reversed:
    # the LIMO then drives in the clicked order.
    rows = xy[::-1]
    with open(OUT, 'w') as f:
        for x, y in rows:
            f.write(f'{x:.7f},{y:.7f},1.0\n')


def report(xy, length, map_yaml):
    r = turn_radii(xy)
    print(f'path: {len(xy)} points, {length:.2f} m loop, tightest turn radius {r.min():.2f} m')
    if r.min() < MIN_RADIUS:
        print(f'  WARNING: tighter than the LIMO can turn ({MIN_RADIUS} m) near x={xy[r.argmin(), 0]:.2f} '
              f'y={xy[r.argmin(), 1]:.2f}. Click more points there, wider around the turn.')
    if map_yaml:
        d = wall_clearance(xy, map_yaml)
        print(f'  distance to walls: min {d.min():.2f} m, median {np.median(d):.2f} m')
        bad = d < WALL_WARN
        if bad.any():
            k = int(np.argmin(d))
            print(f'  WARNING: {bad.sum()} points closer than {WALL_WARN} m to a wall, worst at x={xy[k, 0]:.2f} '
                  f'y={xy[k, 1]:.2f} ({d[k]:.2f} m). Move the clicks there toward the middle of the track.')


def main():
    map_yaml = next((a for a in sys.argv[1:] if a.endswith('.yaml')), None)
    if any(a in ('-h', '--help') for a in sys.argv[1:]):
        sys.exit(__doc__)

    import rclpy
    from geometry_msgs.msg import PointStamped, PoseStamped
    from nav_msgs.msg import Path
    from rclpy.qos import DurabilityPolicy, QoSProfile

    rclpy.init()
    node = rclpy.create_node('click_path')
    pub = node.create_publisher(Path, '/click_path', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    clicks = []
    lock = threading.Lock()

    def publish(points, closed):
        m = Path()
        m.header.frame_id = 'map'
        m.header.stamp = node.get_clock().now().to_msg()
        pts = list(points) + ([points[0]] if closed and len(points) else [])
        for x, y in pts:
            ps = PoseStamped()
            ps.header = m.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.w = 1.0
            m.poses.append(ps)
        pub.publish(m)

    def on_click(msg):
        if msg.header.frame_id not in ('map', '/map', ''):
            print(f'  ignored a click in frame {msg.header.frame_id} (set RViz Fixed Frame to map)')
            return
        with lock:
            clicks.append((msg.point.x, msg.point.y))
            n = len(clicks)
            publish(clicks, False)
        print(f'  point {n}: x={msg.point.x:.2f} y={msg.point.y:.2f}')

    node.create_subscription(PointStamped, '/clicked_point', on_click, 10)
    print('Click points along the middle of the track in RViz (Publish Point), in driving order.')
    print('Enter = done and save, u = undo, c = clear, q = quit without saving')

    command = []

    def read_stdin():
        for line in sys.stdin:
            command.append(line.strip().lower())
            if command[-1] in ('', 'q'):
                return
        command.append('q')

    threading.Thread(target=read_stdin, daemon=True).start()
    result = None
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
        while command:
            c = command.pop(0)
            with lock:
                if c == 'u' and clicks:
                    clicks.pop()
                    publish(clicks, False)
                    print(f'  undo -> {len(clicks)} points')
                elif c == 'c':
                    clicks.clear()
                    publish(clicks, False)
                    print('  cleared')
                elif c == 'q':
                    print('quit without saving')
                    result = 'quit'
                elif c == '':
                    try:
                        xy, length = make_loop(clicks)
                    except ValueError as e:
                        print(f'  {e}; keep clicking')
                        threading.Thread(target=read_stdin, daemon=True).start()
                        continue
                    save(xy)
                    publish(xy, True)
                    report(xy, length, map_yaml)
                    print(f'saved {OUT}')
                    print('drive.launch.py uses the newest path, so just run:')
                    print('  ros2 launch my_limo_planner drive.launch.py max_speed:=0.5')
                    result = 'saved'
        if result:
            break
    for _ in range(10):       # let the last Path message go out
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
