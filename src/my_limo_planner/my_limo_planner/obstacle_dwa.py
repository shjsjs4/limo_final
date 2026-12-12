import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

try:
    from scipy.spatial import cKDTree
except ImportError:      # scipy 가 없으면 numpy 행렬곱으로 계산 (느림)
    cKDTree = None


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def quintic(d0, v0, d1, L, s):
    # (d0, d0'=v0, d0''=0) -> (d1, 0, 0) 을 길이 L 동안 잇는 5차 다항식. 배열 입력 가능 (브로드캐스트)
    # d(u) = d0 + v0 u + a3 u^3 + a4 u^4 + a5 u^5,  u = clip(s, 0, L)
    u = np.clip(s, 0.0, L)
    h = d1 - d0 - v0 * L
    a3 = (10.0 * h + 4.0 * v0 * L) / L ** 3
    a4 = (-15.0 * h - 7.0 * v0 * L) / L ** 4
    a5 = (6.0 * h + 3.0 * v0 * L) / L ** 5
    return d0 + v0 * u + a3 * u ** 3 + a4 * u ** 4 + a5 * u ** 5


class ObstacleDWA(Node):
    """
    레이스용 로컬 플래너 (Frenet 경로 변형).
    글로벌 레이싱 라인을 기준선으로 '옆으로 D 만큼 이동(ramp) -> 유지(hold) -> 복귀(ramp)' 하는
    후보 경로들을 만들고, 라이다 장애물과 충돌하지 않는 것 중
    (1) 레이싱 라인에서 덜 벗어나고 (2) 곡률이 작아(감속이 필요 없고) (3) 여유 거리가 충분한 것을 고른다.
    장애물이 없으면 레이싱 라인 그대로가 선택된다.
    -> 장애물을 멀리서(horizon) 미리 보고 완만하게 비켜가므로 감속 없이 회피할 수 있다.
    유효한 후보가 없으면 빈 Path 를 발행한다 (pure_pursuit 가 후진 복구를 시작하는 신호).
    """

    def __init__(self):
        super().__init__('obstacle_dwa')

        # ---------------- 파라미터 ----------------
        # 1 = CSV 순서대로, -1 = 반대. drive.launch.py 의 direction 인자로 세 노드에 같은 값을 줌
        self.path_direction = int(self.declare_parameter('path_direction', -1).value)
        self.map_frame = 'map'
        self.base_frame = 'base_link'
        # base_link -> laser_link 앞쪽 오프셋. 실제 LIMO(limo_description URDF) 0.103, Gazebo(ackermann_with_sensor.xacro) 0.1236
        self.laser_x = float(self.declare_parameter('laser_x', 0.103).value)

        self.horizon = 2.5            # 로컬 패스 길이 (m). pure_pursuit.py 의 show_dist 와 같게 (12-12: 4.0 -> 2.5)
        self.ds = 0.1                 # 경로 점 간격 (m)
        # 후보 경로 = 'P 만큼 직진 -> L 동안 옆으로 D 이동 -> H 유지 -> L 동안 복귀'
        # P(늦게 비키기)가 있어야 멀리 있는 장애물 때문에 미리부터 크게 돌지 않는다.
        self.offsets = np.round(np.arange(-0.8, 0.8001, 0.1), 2)   # 옆으로 이동량 D (m, 왼쪽 +)
        # P 를 1.5 m 까지 두었더니 '가장 늦게 비키는' 후보만 골라서 벽/박스 바로 앞에서야 피함 (12-09 실차) -> 0.5 까지
        self.pre_lens = (0.0, 0.25, 0.5)                           # 비키기 전 직진 길이 P (m)
        self.ramp_lens = (0.6, 0.9, 1.3)                           # 이동/복귀 구간 길이 L (m)
        self.hold_lens = (0.0, 0.4, 0.8)                           # 이동한 채로 유지하는 길이 H (m)
        self.min_valid_len = 1.5      # 끝까지 안전한 후보가 없을 때 허용하는 최소 안전 길이 (m)

        # 로봇 몸체를 원 3개(뒤/가운데/앞)로 근사 (LIMO 약 0.32 x 0.22 m)
        self.circle_offsets = (-0.10, 0.0, 0.10)
        self.robot_radius = 0.12
        self.safety_margin = 0.10     # 장애물과 이 거리보다 가까워지면 충돌로 판정 (Gazebo 위치 오차 여유)
        self.min_margin = 0.04        # safety_margin 으로 길이 없을 때(좁은 통로) 허용하는 최소 여유
        self.soft_clear = 0.30        # 여유 거리가 이보다 작으면 감점
        self.max_curvature = 1.7      # LIMO Ackermann 한계 tan(0.42)/0.24 = 1.86 보다 약간 작게
        self.free_curvature = 1.2     # 이 곡률까지는 감점 안 함 (0.5 m/s 에서 횡가속도 0.3 m/s^2)

        # 점수(비용) 가중치
        self.w_offset = 1.0           # 레이싱 라인에서 벗어난 평균 거리
        self.w_curv = 1.0             # free_curvature 를 넘는 곡률 (= 감속 필요). 크면 완만하게 크게 돈다
        self.w_clear = 3.0            # soft_clear 보다 부족한 여유 거리
        self.w_switch = 0.3           # 이전에 고른 D 와의 차이 (좌/우 왔다갔다 방지)

        # ---------------- 상태 ----------------
        self.global_xy = None
        self.amcl_pose = None
        self.scan = None              # (ranges, angles) 원본
        self.path_idx = None
        self.prev_offset = 0.0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Path, '/global_path', self.path_callback, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.pose_callback, qos)
        # 실제 YDLidar 는 BEST_EFFORT 로 보내므로 센서용 QoS 로 받아야 한다 (기본 QoS(RELIABLE)로는 한 개도 안 옴).
        # BEST_EFFORT 구독은 Gazebo 의 RELIABLE 라이다도 받을 수 있다.
        self.create_subscription(LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data)

        self.local_pub = self.create_publisher(Path, '/local_path', 10)

        self.build_candidates()
        self.create_timer(0.1, self.plan)
        self.get_logger().info(f'로컬 플래너 시작 (후보 경로 {len(self.cand_params)}개)')

    # ------------------------------------------------------------------
    def build_candidates(self):
        self.n_pts = int(round(self.horizon / self.ds)) + 1
        self.s_grid = np.arange(self.n_pts) * self.ds
        # D=0 이면 직진/유지 길이는 의미 없으므로 하나만 남김
        self.cand_params = np.array([(D, L, H, P) for D in self.offsets
                                     for L in self.ramp_lens for H in self.hold_lens for P in self.pre_lens
                                     if D != 0.0 or (H == 0.0 and P == 0.0)])

    def lateral_profiles(self, d0, v0):
        # 각 후보의 옆 이동량 d(s) (K,N): pre(d0 유지) -> ramp_in(d0->D) -> hold -> ramp_out(D->0)
        s = self.s_grid[None, :]
        D, L, H, P = (self.cand_params[:, i:i + 1] for i in range(4))
        has_pre = P > 0.0
        # 직진 구간: 지금 헤딩(v0)에서 시작해 옆 거리 d0 를 유지하는 방향으로 정렬
        d_pre = quintic(d0, v0, d0, np.maximum(P, 1e-3), s)
        # 직진 구간이 있으면 이동은 기울기 0 에서, 없으면 지금 헤딩에서 바로 시작
        d_in = quintic(d0, np.where(has_pre, 0.0, v0), D, L, s - P)
        d_out = quintic(D, 0.0, 0.0, L, s - P - L - H)
        return np.where(s <= P, d_pre, np.where(s <= P + L + H, d_in, d_out))

    # ------------------------------------------------------------------
    def path_callback(self, msg):
        if not msg.poses:
            return
        self.global_xy = np.array([[p.pose.position.x, p.pose.position.y] for p in msg.poses])
        self.get_logger().info('✅ 플래너: 글로벌 패스 수신 완료!', once=True)

    def pose_callback(self, msg):
        self.amcl_pose = msg.pose.pose

    def scan_callback(self, msg):
        r = np.asarray(msg.ranges, dtype=float)
        a = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        ok = np.isfinite(r) & (r > max(msg.range_min, 0.05)) & (r < self.horizon + 1.0)
        self.scan = (r[ok], a[ok])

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
                return
        d = np.hypot(g[:, 0] - x, g[:, 1] - y)
        self.path_idx = int(np.argmin(d))

    def path_ahead(self, back_pts, length):
        # 현재 인덱스 기준 뒤 back_pts 개 ~ 앞 length(m) 까지의 글로벌 경로 인덱스 (주행 방향 순서)
        g = self.global_xy
        n = len(g)
        idxs = [(self.path_idx - self.path_direction * k) % n for k in range(back_pts, 0, -1)]
        idxs.append(self.path_idx)
        acc = 0.0
        for k in range(1, n):
            i = (self.path_idx + self.path_direction * k) % n
            acc += float(np.hypot(*(g[i] - g[idxs[-1]])))
            idxs.append(i)
            if acc >= length:
                break
        return idxs

    def obstacles_map(self, x, y, yaw):
        if self.scan is None:
            return np.zeros((0, 2))
        r, a = self.scan
        lx = r * np.cos(a) + self.laser_x
        ly = r * np.sin(a)
        c, s = math.cos(yaw), math.sin(yaw)
        return np.stack([x + c * lx - s * ly, y + s * lx + c * ly], axis=1)

    # ------------------------------------------------------------------
    def plan(self):
        if self.global_xy is None:
            self.get_logger().warning('플래너 대기 중... 글로벌 패스가 없습니다.', throttle_duration_sec=2.0)
            return
        pose = self.get_pose()
        if pose is None:
            self.get_logger().warning('플래너 대기 중... 현재 위치(TF/AMCL) 데이터가 없습니다.', throttle_duration_sec=2.0)
            return
        x, y, yaw = pose
        self.update_path_index(x, y)

        # 기준선(글로벌 경로 앞 구간)을 호 길이로 매개화
        ref = self.global_xy[self.path_ahead(3, self.horizon + 1.5)]
        seg_len = np.hypot(*np.diff(ref, axis=0).T)
        cum = np.concatenate([[0.0], np.cumsum(seg_len)])

        # 로봇의 Frenet 좌표 (s_r: 기준선 위치, d0: 옆 거리(왼쪽 +), v0: d'(s) = tan(헤딩 오차))
        a, ab = ref[:-1], np.diff(ref, axis=0)
        t = np.clip(((x - a[:, 0]) * ab[:, 0] + (y - a[:, 1]) * ab[:, 1]) / np.maximum(seg_len ** 2, 1e-9), 0, 1)
        px, py = a[:, 0] + t * ab[:, 0], a[:, 1] + t * ab[:, 1]
        j = int(np.argmin(np.hypot(px - x, py - y)))
        s_r = cum[j] + t[j] * seg_len[j]
        th_r = math.atan2(ab[j, 1], ab[j, 0])
        d0 = -math.sin(th_r) * (x - px[j]) + math.cos(th_r) * (y - py[j])
        v0 = math.tan(max(-1.0, min(1.0, wrap(yaw - th_r))))

        # 기준선 위의 정점들 (N 개) 과 방향
        st = s_r + self.s_grid
        rx = np.interp(st, cum, ref[:, 0])
        ry = np.interp(st, cum, ref[:, 1])
        th = np.unwrap(np.arctan2(np.gradient(ry), np.gradient(rx)))
        nx, ny = -np.sin(th), np.cos(th)

        # 후보 경로들 (K,N,2)
        d = self.lateral_profiles(d0, v0)
        cx = rx[None] + d * nx[None]
        cy = ry[None] + d * ny[None]
        hx, hy = np.gradient(cx, axis=1), np.gradient(cy, axis=1)
        heading = np.unwrap(np.arctan2(hy, hx), axis=1)
        step = np.maximum(np.hypot(hx, hy), 1e-6)
        curv = np.abs(np.gradient(heading, axis=1) / step)

        best = self.choose_best(cx, cy, heading, curv, d, self.obstacles_map(x, y, yaw), (x, y))

        msg = Path()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        if best is None:
            self.get_logger().warning('플래너: 충돌 없는 경로 없음!', throttle_duration_sec=0.5)
        else:
            for px_, py_ in best:
                p = PoseStamped()
                p.header.frame_id = self.map_frame
                p.pose.position.x = float(px_)
                p.pose.position.y = float(py_)
                p.pose.orientation.w = 1.0
                msg.poses.append(p)
        # 유효 경로가 없어도 (빈 경로로) 항상 발행 -> pure_pursuit 가 '경로 없음'을 바로 알 수 있음
        self.local_pub.publish(msg)

    def choose_best(self, cx, cy, heading, curv, d, obs, robot_xy):
        K, N = cx.shape
        if len(obs):
            obs = obs[np.hypot(obs[:, 0] - robot_xy[0], obs[:, 1] - robot_xy[1]) < self.horizon + 0.5]
        if len(obs) == 0:
            clear = np.full((K, N), np.inf)
        else:
            # 5cm 격자로 장애물 점 솎아내기 (계산량 감소)
            obs = np.unique(np.round(obs / 0.05), axis=0) * 0.05
            offs = np.array(self.circle_offsets)
            ccx = (cx[..., None] + offs * np.cos(heading)[..., None]).reshape(-1)
            ccy = (cy[..., None] + offs * np.sin(heading)[..., None]).reshape(-1)
            c = np.stack([ccx, ccy], axis=1)
            if cKDTree is not None:
                # 여유 거리는 soft_clear 까지만 의미 있으므로 그 이상은 inf 로 둬서 빠르게 탐색
                dist, _ = cKDTree(obs).query(c, distance_upper_bound=self.robot_radius + self.soft_clear + 0.3)
            else:
                d2 = (c * c).sum(axis=1)[:, None] + (obs * obs).sum(axis=1)[None, :] - 2.0 * c @ obs.T
                dist = np.sqrt(np.maximum(d2.min(axis=1), 0.0))
            clear = dist.reshape(K, N, -1).min(axis=2) - self.robot_radius
        clear[:, 0] = np.inf          # 현재 위치는 판정에서 제외

        # 처음으로 충돌하거나 곡률 한계를 넘는 점 직전까지만 유효한 길이로 인정
        # 넉넉한 여유(safety_margin)로 먼저 찾고, 없으면 좁은 통로용 최소 여유(min_margin)로 다시 찾음
        for margin in (self.safety_margin, self.min_margin):
            bad = (clear < margin) | (curv > self.max_curvature)
            first_bad = np.where(bad.any(axis=1), bad.argmax(axis=1), N)
            full = first_bad == N
            if full.any():
                cand = full
            else:
                cand = first_bad * self.ds >= self.min_valid_len
            if cand.any():
                break
        else:
            self.prev_offset = 0.0
            return None

        idx = np.arange(N)[None, :]
        valid = idx < first_bad[:, None]
        min_clear = np.where(valid, clear, np.inf).min(axis=1)
        max_curv = np.where(valid, curv, 0.0).max(axis=1)
        D = self.cand_params[:, 0]
        cost = (self.w_offset * np.abs(d).mean(axis=1)
                + self.w_curv * np.maximum(max_curv - self.free_curvature, 0.0)
                + self.w_clear * np.maximum(self.soft_clear - min_clear, 0.0)
                # 좌/우가 바뀔 때만 감점. 크기 변화까지 감점하면 '지난번 D 유지'가 늘 싸서
                # 장애물을 지나고도 레이싱 라인으로 늦게 돌아오고 0.1 m 옆에 붙어 버림 (12-09)
                + self.w_switch * np.where(D * self.prev_offset < 0, np.abs(D - self.prev_offset), 0.0)
                + 2.0 * (N - first_bad) * self.ds)          # 부분 경로는 짧을수록 감점
        cost[~cand] = np.inf
        k = int(np.argmin(cost))
        self.prev_offset = float(D[k])
        if abs(D[k]) > 1e-6:
            self.get_logger().info(
                f'회피 경로: D={D[k]:+.1f}m pre={self.cand_params[k, 3]:.1f}m '
                f'ramp={self.cand_params[k, 1]:.1f}m hold={self.cand_params[k, 2]:.1f}m '
                f'max_k={max_curv[k]:.2f} clear={min_clear[k]:.2f} margin={margin:.2f}'
                f'{"" if full.any() else " (부분)"}',
                throttle_duration_sec=0.5)
        n_ok = int(first_bad[k])
        return np.stack([cx[k, :n_ok], cy[k, :n_ok]], axis=1)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleDWA()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
