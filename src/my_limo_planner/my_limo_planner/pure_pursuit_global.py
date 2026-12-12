import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.time import Time
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Path
from tf2_ros import Buffer, TransformListener


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def to_robot_frame(pts, x, y, yaw):
    # map 좌표 (N,2) -> 로봇 기준 좌표 (x: 앞, y: 왼쪽)
    c, s = math.cos(yaw), math.sin(yaw)
    dx = pts[:, 0] - x
    dy = pts[:, 1] - y
    return np.stack([c * dx + s * dy, -s * dx + c * dy], axis=1)


class GlobalPurePursuit(Node):
    """
    Q1(장애물 없는 맵) 전용 pure pursuit.
    /global_path(레이싱 라인)만 최고속도로 따라간다. 라이다, /local_path, /map 은 사용하지 않는다.
    감속은 앞쪽 경로 곡률이 클 때만 한다. 추종 방식/속도 파라미터는 pure_pursuit.py 와 같다.
    """

    def __init__(self):
        super().__init__('pure_pursuit_global')

        # ---------------- 파라미터 (pure_pursuit.py 와 같은 값) ----------------
        # 1 = CSV 순서대로, -1 = 반대. drive.launch.py 의 direction 인자로 세 노드에 같은 값을 줌
        self.path_direction = int(self.declare_parameter('path_direction', -1).value)
        self.map_frame = 'map'
        self.base_frame = 'base_link'

        # 최고속도/하한은 실행할 때 바꿀 수 있습니다:
        #   ros2 run my_limo_planner pure_pursuit_global --ros-args -p max_speed:=0.4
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

        # ---------------- 상태 ----------------
        self.global_xy = None
        self.amcl_pose = None
        self.path_idx = None
        self.cmd_speed = 0.0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Path, '/global_path', self.global_callback, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.pose_callback, qos)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_timer(0.1, self.control)
        self.get_logger().info(f'Q1용 글로벌 패스 추종 노드 시작 (최고속도 {self.max_speed:.2f} m/s, 글로벌 패스 대기 중...)')

    # ------------------------------------------------------------------
    def global_callback(self, msg):
        if len(msg.poses) < 2:
            return
        self.global_xy = np.array([[p.pose.position.x, p.pose.position.y] for p in msg.poses])
        self.get_logger().info(f'✅ 글로벌 패스 수신 완료! ({len(self.global_xy)}개 점)', once=True)

    def pose_callback(self, msg):
        self.amcl_pose = msg.pose.pose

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
        # 현재 인덱스부터 주행 방향으로 length(m) 까지의 글로벌 경로 점들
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

    def speed_limit(self, pts):
        # 앞쪽 경로의 곡률로 낼 수 있는 최고속도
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
        return max(min(v, self.max_speed), self.min_speed)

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

    def control(self):
        if self.global_xy is None:
            self.get_logger().warning('글로벌 패스가 없습니다 (global_path_publisher 실행 확인)', throttle_duration_sec=2.0)
            return
        pose = self.get_pose()
        if pose is None:
            self.get_logger().warning('현재 위치(TF/AMCL)가 없습니다 (localization 실행 확인)', throttle_duration_sec=2.0)
            return
        x, y, yaw = pose
        dist_to_path = self.update_path_index(x, y)

        path = self.global_ahead(4.0)
        local = to_robot_frame(path, x, y, yaw)
        d = np.hypot(local[:, 0], local[:, 1])
        speed = self.ramp_speed(self.speed_limit(path))

        lookahead = self.lookahead_base + self.lookahead_gain * speed
        lookahead = min(self.lookahead_max, max(self.lookahead_min, lookahead))
        target = local[-1]
        for i in range(len(local)):
            if d[i] >= lookahead and local[i, 0] > 0.0:
                target = local[i]
                break
        tx, ty = float(target[0]), float(target[1])

        if tx <= 0.0:
            # 목표가 뒤쪽: Ackermann 은 제자리 회전이 안 되므로 천천히 최대 조향으로 돌기
            self.cmd_speed = 0.15
            self.publish(0.15, math.copysign(0.15 * self.max_curvature, ty))
            self.get_logger().info('목표가 뒤쪽 -> 최대 조향으로 회전 중...', throttle_duration_sec=1.0)
            return

        ld = max(math.hypot(tx, ty), 0.1)
        curvature = 2.0 * ty / (ld * ld)       # = 2 sin(alpha) / Ld
        curvature = max(-self.max_curvature, min(self.max_curvature, curvature))
        self.publish(speed, speed * curvature)

        self.get_logger().info('✅ 정상 주행! 글로벌 패스 주행 중...', throttle_duration_sec=1.0)
        self.get_logger().info(
            f'[GLOBAL] v={speed:.2f} k={curvature:.2f} Ld={lookahead:.2f} dist_to_path={dist_to_path:.2f}m',
            throttle_duration_sec=0.5)


def main(args=None):
    rclpy.init(args=args)
    node = GlobalPurePursuit()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
