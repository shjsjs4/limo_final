import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def to_robot_frame(pts, x, y, yaw):
    # map 좌표 (N,2) -> 로봇 기준 좌표 (x: 앞, y: 왼쪽)
    c, s = math.cos(yaw), math.sin(yaw)
    dx = pts[:, 0] - x
    dy = pts[:, 1] - y
    return np.stack([c * dx + s * dy, -s * dx + c * dy], axis=1)


def dist_to_polyline(pts, poly):
    # 각 점(M,2)에서 꺾은선(P,2)까지의 최소 거리
    a, ab = poly[:-1], np.diff(poly, axis=0)
    ap = pts[:, None, :] - a[None]
    t = np.clip((ap * ab[None]).sum(axis=2) / np.maximum((ab * ab).sum(axis=1), 1e-9)[None], 0.0, 1.0)
    diff = ap - t[..., None] * ab[None]
    return np.hypot(diff[..., 0], diff[..., 1]).min(axis=1)


class SwitchingPurePursuit(Node):
    """
    레이스용 pure pursuit.
    TRACK    : 앞쪽 글로벌 패스가 장애물(지도에 없는 라이다 점)에 막혀 있지 않으면 글로벌 패스(GLOBAL),
               막혀 있으면 obstacle_dwa 의 /local_path(LOCAL, 미리 비켜가는 경로)를 최고속도로 따라간다.
               감속은 (1) 앞쪽 경로 곡률이 클 때 (2) 로컬 패스가 짧을 때
               (3) 바로 앞에 장애물이 있을 때(긴급 제동)만 한다.
    RECOVERY : 회피 중 플래너가 충돌 없는 경로를 못 찾으면 조향하며 잠깐 후진한 뒤 TRACK 재시도
    """

    def __init__(self):
        super().__init__('pure_pursuit')

        # ---------------- 파라미터 ----------------
        # 1 = CSV 순서대로, -1 = 반대. drive.launch.py 의 direction 인자로 세 노드에 같은 값을 줌
        self.path_direction = int(self.declare_parameter('path_direction', -1).value)
        self.map_frame = 'map'
        self.base_frame = 'base_link'
        # base_link -> laser_link 앞쪽 오프셋. 실제 LIMO(limo_description URDF) 0.103, Gazebo(ackermann_with_sensor.xacro) 0.1236
        self.laser_x = float(self.declare_parameter('laser_x', 0.103).value)

        # 최고속도/하한은 실행할 때 바꿀 수 있습니다: --ros-args -p max_speed:=0.5
        self.max_speed = float(self.declare_parameter('max_speed', 1.0).value)   # 최고속도 (m/s)
        self.min_speed = float(self.declare_parameter('min_speed', 0.3).value)   # 곡률 감속 시 하한 (m/s)
        self.min_speed = min(self.min_speed, self.max_speed)
        self.max_lat_accel = 1.2        # 허용 횡가속도 (m/s^2): 곡률 k 에서 속도 = sqrt(a / k)
        self.brake_accel = 1.0          # 감속 계획용 감속도 (m/s^2)
        self.accel_step = 0.08          # 제어 주기(0.1s)당 최대 가속량 (m/s)
        self.decel_step = 0.15          # 제어 주기당 최대 감속량 (m/s)
        self.lookahead_min = 0.4        # lookahead = clip(lookahead_gain * v + lookahead_base, min, max)
        self.lookahead_max = 0.8
        self.lookahead_base = 0.25
        self.lookahead_gain = 0.35
        self.max_curvature = 1.86       # LIMO Ackermann: tan(0.42)/0.24
        self.steer_sign = 1.0           # 로봇이 경로 반대쪽으로 꺾으면 -1.0

        # 긴급 제동: 로봇 앞 (front_x ~ front_x + 속도*brake_time + 0.1) x (+-half_width) 상자에 장애물이 있으면 정지
        self.front_x = 0.17
        self.half_width = 0.13
        self.brake_time = 0.6           # 0.35 는 실차 1 m/s 에서 거의 닿고서야 멈춤 (12-09) -> 1 m/s 에서 앞 0.87 m 까지 봄

        self.local_timeout = 0.5        # 회피 중 이 시간 이상 /local_path 가 안 오면 정지
        self.no_path_timeout = 0.2      # '경로 없음' 이 이 시간 이상 계속되면 후진 복구
        self.recovery_speed = 0.2       # 후진 속도
        self.recovery_time = 1.2
        # 라이다(+-120도)로는 뒤가 안 보이므로 후진 경로는 /map(정적 지도)으로 벽 충돌을 미리 검사
        self.rear_check_pts = np.array([[-0.21, 0.0], [-0.21, 0.13], [-0.21, -0.13],
                                        [-0.08, 0.14], [-0.08, -0.14], [0.08, 0.14], [0.08, -0.14]])

        # ---------------- 상태 ----------------
        self.state = 'TRACK'
        self.global_xy = None
        self.local_xy = None
        self.local_rx_time = None
        self.amcl_pose = None
        self.scan_pts = None
        self.grid = None                # (occupied bool 배열, 해상도, 원점 x, 원점 y)
        self.path_idx = None
        self.cmd_speed = 0.0
        self.no_path_since = None
        self.blocked_since = None
        # 로그용 모드: 'LOCAL' = 글로벌 패스가 장애물에 막혀 회피 경로 주행 중, 'GLOBAL' = 레이싱 라인 주행 중
        # (장애물이 없으면 /local_path 가 레이싱 라인과 같으므로, 주행 자체는 모드와 상관없이 /local_path 를 따라감)
        self.mode = 'GLOBAL'
        self.show_dist = 2.5            # 앞쪽 이 거리(m)까지의 글로벌 패스가 막혔는지 확인 (obstacle_dwa 의 horizon 과 같게)
        self.block_margin = 0.25        # 글로벌 패스에서 이 거리 안에 '지도에 없는' 라이다 점이 있으면 막힘
        self.avoid_dev = 0.15           # 막힘이 풀려도 로컬 패스가 이 거리 이상 벗어나 있으면 아직 회피 중
        self.recovery_until = 0.0
        self.recovery_omega = 0.0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Path, '/global_path', self.global_callback, 10)
        self.create_subscription(Path, '/local_path', self.local_callback, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.pose_callback, qos)
        # 실제 YDLidar 는 BEST_EFFORT 로 보내므로 센서용 QoS 로 받아야 한다 (기본 QoS(RELIABLE)로는 한 개도 안 옴).
        # BEST_EFFORT 구독은 Gazebo 의 RELIABLE 라이다도 받을 수 있다.
        self.create_subscription(LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, qos)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_timer(0.1, self.control)

    # ------------------------------------------------------------------
    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def global_callback(self, msg):
        if len(msg.poses) < 2:
            return
        self.global_xy = np.array([[p.pose.position.x, p.pose.position.y] for p in msg.poses])

    def local_callback(self, msg):
        self.local_xy = np.array([[p.pose.position.x, p.pose.position.y] for p in msg.poses]).reshape(-1, 2)
        # 수신 시각은 내 시계로 기록 (두 노드의 use_sim_time 설정이 달라도 동작)
        self.local_rx_time = self.now()

    def pose_callback(self, msg):
        self.amcl_pose = msg.pose.pose

    def map_callback(self, msg):
        info = msg.info
        data = np.asarray(msg.data, dtype=np.int16).reshape(info.height, info.width)
        self.grid = (data > 50, info.resolution, info.origin.position.x, info.origin.position.y)

    def scan_callback(self, msg):
        r = np.asarray(msg.ranges, dtype=float)
        a = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        ok = np.isfinite(r) & (r > max(msg.range_min, 0.05)) & (r < self.show_dist + 0.5)
        x = r[ok] * np.cos(a[ok]) + self.laser_x
        y = r[ok] * np.sin(a[ok])
        self.scan_pts = np.stack([x, y], axis=1)

    def get_pose(self):
        # TF(map->base_link)는 오도메트리로 계속 갱신되므로 /amcl_pose(0.25m 이동마다 갱신)보다 부드럽다
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
            tr = t.transform
            return tr.translation.x, tr.translation.y, yaw_from_quat(tr.rotation)
        except Exception:
            if self.amcl_pose is None:
                return None
            p = self.amcl_pose
            return p.position.x, p.position.y, yaw_from_quat(p.orientation)

    # ------------------------------------------------------------------
    def update_path_index(self, x, y):
        g = self.global_xy
        n = len(g)
        if self.path_idx is not None and self.path_idx < n:
            # 직전 인덱스 근처(뒤 2m, 앞 5m)에서만 탐색 -> 가까이 지나가는 다른 구간으로 점프 방지
            cand = (self.path_idx + np.arange(-10, 26) * self.path_direction) % n
            d = np.hypot(g[cand, 0] - x, g[cand, 1] - y)
            j = int(np.argmin(d))
            if d[j] < 1.5:
                self.path_idx = int(cand[j])
                return float(d[j])
        d = np.hypot(g[:, 0] - x, g[:, 1] - y)
        self.path_idx = int(np.argmin(d))
        return float(d[self.path_idx])

    def global_ahead(self, length):
        g = self.global_xy
        n = len(g)
        idxs = [self.path_idx]
        acc = 0.0
        for k in range(1, n):
            i = (self.path_idx + self.path_direction * k) % n
            acc += float(np.hypot(*(g[i] - g[idxs[-1]])))
            idxs.append(i)
            if acc >= length:
                break
        return g[idxs]

    def not_on_map(self, pts, x, y, yaw):
        # 로봇 기준 점들 중 /map 의 벽(주변 +-2칸 = 10cm, 위치 오차 여유) 위에 있지 않은 점 = 새 장애물
        if self.grid is None:
            return pts
        occ, res, ox, oy = self.grid
        h, w = occ.shape
        c, s = math.cos(yaw), math.sin(yaw)
        col = np.floor((x + c * pts[:, 0] - s * pts[:, 1] - ox) / res).astype(int)
        row = np.floor((y + s * pts[:, 0] + c * pts[:, 1] - oy) / res).astype(int)
        wall = np.zeros(len(pts), dtype=bool)
        for dr in range(-2, 3):
            for dc in range(-2, 3):
                r, cc = row + dr, col + dc
                ok = (r >= 0) & (r < h) & (cc >= 0) & (cc < w)
                wall[ok] |= occ[r[ok], cc[ok]]
        return pts[~wall]

    def global_blocked(self, x, y, yaw):
        # 앞쪽 글로벌 패스 위(block_margin 이내)에 지도에 없는 라이다 점이 3개 이상 있으면 막힘
        if self.scan_pts is None or len(self.scan_pts) == 0:
            return False
        g = to_robot_frame(self.global_ahead(self.show_dist), x, y, yaw)
        pts = self.scan_pts[dist_to_polyline(self.scan_pts, g) < self.block_margin]
        return len(pts) >= 3 and len(self.not_on_map(pts, x, y, yaw)) >= 3

    def update_mode(self, x, y, yaw, path):
        if self.global_blocked(x, y, yaw):
            mode = 'LOCAL'
        elif (self.mode == 'LOCAL' and path is not None
              and dist_to_polyline(path, self.global_ahead(5.0)).max() > self.avoid_dev):
            mode = 'LOCAL'              # 장애물은 지나쳤지만 아직 레이싱 라인으로 돌아오는 중
        else:
            mode = 'GLOBAL'
        if mode != self.mode:
            self.get_logger().info('⚠️ 장애물 발견! DWA 로컬 패스로 회피 시작' if mode == 'LOCAL'
                                   else '↩️ 장애물 통과! 글로벌 패스로 복귀')
            self.mode = mode
        if mode == 'LOCAL':
            self.get_logger().info('⚠️ 장애물 발견! DWA 로컬 패스로 회피 중...', throttle_duration_sec=1.0)
        else:
            self.get_logger().info('✅ 정상 주행! 글로벌 패스 주행 중...', throttle_duration_sec=1.0)

    def front_blocked(self, speed):
        # 긴급 제동 상자 안에 라이다 점이 있는지
        if self.scan_pts is None or len(self.scan_pts) == 0:
            return False
        p = self.scan_pts
        reach = self.front_x + max(speed, 0.2) * self.brake_time + 0.1
        box = (p[:, 0] > self.front_x) & (p[:, 0] < reach) & (np.abs(p[:, 1]) < self.half_width)
        return int(box.sum()) >= 2

    def speed_limit(self, local, start):
        # 앞쪽 경로의 곡률과 남은 길이로 낼 수 있는 최고속도
        pts = local[start:]
        if len(pts) < 3:
            return self.min_speed
        seg = np.hypot(*np.diff(pts, axis=0).T)
        dist = np.concatenate([[0.0], np.cumsum(seg)])
        th = np.unwrap(np.arctan2(*np.diff(pts, axis=0).T[::-1]))
        k = np.abs(np.diff(th)) / np.maximum(seg[1:], 1e-3)
        v = self.max_speed
        if len(k):
            # 곡률 k 인 지점(거리 s)에서 sqrt(a/k) 로 달리려면 지금은 sqrt(vk^2 + 2*b*s) 이하
            vk = np.sqrt(self.max_lat_accel / np.maximum(k, 1e-3))
            v = min(v, float(np.min(np.sqrt(vk ** 2 + 2.0 * self.brake_accel * dist[1:-1]))))
        # 경로 끝에서 멈출 수 있는 속도 (로컬 패스가 짧다 = 앞이 막혀 있다)
        if dist[-1] < self.show_dist - 0.5:
            v = min(v, math.sqrt(2.0 * self.brake_accel * max(dist[-1] - 0.3, 0.0)))
        return max(min(v, self.max_speed), 0.0)

    # ------------------------------------------------------------------
    def publish(self, speed, omega):
        cmd = Twist()
        cmd.linear.x = float(speed)
        cmd.angular.z = float(self.steer_sign * omega)
        self.cmd_pub.publish(cmd)

    def ramp_speed(self, target):
        # 가속은 천천히, 감속은 빠르게
        if target > self.cmd_speed:
            self.cmd_speed = min(target, self.cmd_speed + self.accel_step)
        else:
            self.cmd_speed = max(target, self.cmd_speed - self.decel_step)
        return self.cmd_speed

    def rear_free_time(self, x, y, yaw, omega, duration):
        # (x, y, yaw) 에서 omega 로 후진할 때 /map 의 벽에 닿기 전까지 걸리는 시간
        if self.grid is None:
            return duration
        occ, res, ox, oy = self.grid
        h, w = occ.shape
        dt = 0.05
        for i in range(1, int(duration / dt) + 1):
            yaw += omega * dt
            x -= self.recovery_speed * math.cos(yaw) * dt
            y -= self.recovery_speed * math.sin(yaw) * dt
            c, s = math.cos(yaw), math.sin(yaw)
            px = x + c * self.rear_check_pts[:, 0] - s * self.rear_check_pts[:, 1]
            py = y + s * self.rear_check_pts[:, 0] + c * self.rear_check_pts[:, 1]
            col = ((px - ox) / res).astype(int)
            row = ((py - oy) / res).astype(int)
            inside = (col >= 0) & (col < w) & (row >= 0) & (row < h)
            if occ[row[inside], col[inside]].any():
                return (i - 1) * dt
        return duration

    def start_recovery(self, now, x, y, yaw):
        self.state = 'RECOVERY'
        # 후진 중 omega>0 이면 앞머리가 왼쪽으로 돈다
        # 헤딩이 경로 방향과 많이 틀어졌으면 -> 경로 방향으로 앞머리를 돌림 (3점 턴)
        # 아니면 -> 앞머리를 앞쪽 장애물 반대쪽으로 돌림 (장애물이 오른쪽(-)이면 omega>0)
        g = self.global_xy
        nxt = g[(self.path_idx + self.path_direction) % len(g)] - g[self.path_idx]
        err = math.atan2(nxt[1], nxt[0]) - yaw
        err = math.atan2(math.sin(err), math.cos(err))
        if abs(err) > math.radians(30):
            side = 1.0 if err > 0 else -1.0
        else:
            p = self.scan_pts if self.scan_pts is not None else np.zeros((0, 2))
            front = p[(p[:, 0] > 0.0) & (p[:, 0] < 0.8) & (np.abs(p[:, 1]) < 0.4)]
            side = -1.0 if len(front) and float(np.mean(front[:, 1])) > 0 else 1.0
        # 원하는 방향 -> 반대 방향 -> 직진 후진 순서로, 뒤쪽 벽에 닿지 않고 가장 오래 후진할 수 있는 것 선택
        best_t, best_w = -1.0, 0.0
        for sd in (side, -side, 0.0):
            w = sd * self.recovery_speed * self.max_curvature
            t = self.rear_free_time(x, y, yaw, w, self.recovery_time)
            if t > best_t + 0.2:
                best_t, best_w = t, w
        self.recovery_omega = best_w
        self.recovery_until = now + max(best_t - 0.1, 0.0)
        self.get_logger().warning(f'충돌 없는 경로 없음 -> 후진 복구 시작 ({best_t:.1f}s)')

    def control(self):
        if self.global_xy is None:
            return
        pose = self.get_pose()
        if pose is None:
            return
        x, y, yaw = pose
        now = self.now()
        dist_to_path = self.update_path_index(x, y)

        # ---------------- 후진 복구 ----------------
        if self.state == 'RECOVERY':
            if now < self.recovery_until and self.rear_free_time(x, y, yaw, self.recovery_omega, 0.2) >= 0.2:
                self.cmd_speed = 0.0
                self.publish(-self.recovery_speed, self.recovery_omega)
                return
            self.state = 'TRACK'
            self.no_path_since = None
            self.get_logger().info('후진 복구 완료 -> 주행 재개')

        # ---------------- 따라갈 경로 선택 ----------------
        # 글로벌 패스가 장애물에 막혀 있으면 LOCAL(로컬 패스 추종), 아니면 GLOBAL(글로벌 패스 추종)
        fresh = self.local_rx_time is not None and now - self.local_rx_time < self.local_timeout
        local_ok = fresh and len(self.local_xy) >= 2
        self.update_mode(x, y, yaw, self.local_xy if local_ok else None)

        if self.mode == 'GLOBAL':
            self.no_path_since = None
            path = self.global_ahead(4.0)
        elif local_ok:
            self.no_path_since = None
            path = self.local_xy
        elif fresh:
            # 회피해야 하는데 플래너가 충돌 없는 경로를 못 찾음 -> 정지 후 후진 복구
            if self.no_path_since is None:
                self.no_path_since = now
            if now - self.no_path_since > self.no_path_timeout:
                self.start_recovery(now, x, y, yaw)
            self.cmd_speed = 0.0
            self.publish(0.0, 0.0)
            return
        else:
            # 회피해야 하는데 /local_path 가 안 옴 -> 장애물로 돌진하지 않도록 정지
            self.cmd_speed = 0.0
            self.publish(0.0, 0.0)
            self.get_logger().warning('회피 중 /local_path 수신 안 됨 (obstacle_dwa 실행 확인) -> 정지',
                                      throttle_duration_sec=1.0)
            return

        # ---------------- pure pursuit ----------------
        local = to_robot_frame(path, x, y, yaw)
        d = np.hypot(local[:, 0], local[:, 1])
        start = int(np.argmin(d))

        target_speed = self.speed_limit(path, start)
        if self.front_blocked(self.cmd_speed):
            # 바로 앞 장애물: 정지, 1초 넘게 계속되면 후진 복구
            if self.blocked_since is None:
                self.blocked_since = now
            if now - self.blocked_since > 1.0:
                self.blocked_since = None
                self.start_recovery(now, x, y, yaw)
            self.cmd_speed = 0.0
            self.publish(0.0, 0.0)
            self.get_logger().warning('🛑 바로 앞 장애물 -> 긴급 정지', throttle_duration_sec=0.5)
            return
        self.blocked_since = None
        speed = self.ramp_speed(target_speed)

        lookahead = self.lookahead_base + self.lookahead_gain * speed
        lookahead = min(self.lookahead_max, max(self.lookahead_min, lookahead))
        target = local[-1]
        for i in range(start, len(local)):
            if d[i] >= lookahead and local[i, 0] > 0.0:
                target = local[i]
                break
        tx, ty = float(target[0]), float(target[1])

        if tx <= 0.0:
            # 목표가 뒤쪽: Ackermann 은 제자리 회전이 안 되므로 천천히 최대 조향으로 돌기
            speed = 0.15
            self.publish(speed, math.copysign(speed * self.max_curvature, ty))
            self.get_logger().info('목표가 뒤쪽 -> 최대 조향으로 회전 중...', throttle_duration_sec=1.0)
            return

        ld = max(math.hypot(tx, ty), 0.1)
        curvature = 2.0 * ty / (ld * ld)       # = 2 sin(alpha) / Ld
        curvature = max(-self.max_curvature, min(self.max_curvature, curvature))
        self.publish(speed, speed * curvature)

        self.get_logger().info(
            f'[{self.mode}] v={speed:.2f} k={curvature:.2f} Ld={lookahead:.2f} dist_to_path={dist_to_path:.2f}m',
            throttle_duration_sec=0.5)


def main(args=None):
    rclpy.init(args=args)
    node = SwitchingPurePursuit()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
