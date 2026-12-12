# limo_final: 실제 LIMO PRO 주행

실제 LIMO PRO(Ackermann 모드)로 지도를 만들고, 그 지도 위에서 위치를 추정한 뒤
글로벌 경로(레이싱 라인)를 pure pursuit로 따라가며 DWA로 장애물을 피합니다.
명령은 모두 **LIMO 안에서** 실행합니다. 저장소 위치는 `~/Documents/limo_final`입니다.

LIMO가 Ackermann 모드에서 `/odom`을 보내지 않으면 먼저
[tools/patches/README.md](tools/patches/README.md)의 드라이버 패치를 적용합니다.

## 실행 순서

각 창(터미널)마다 먼저 아래를 실행합니다.

```bash
source ~/Documents/limo_final/install/setup.bash
```

| 순서 | 할 일 | 명령 |
|---|---|---|
| 1 | bringup (URDF, 드라이버, 라이다, EKF) | `ros2 launch my_limo_planner bringup_real.launch.py` |
| 2 | 위치 추정 (map_server + AMCL, 지도 `maps/real_map2.yaml`) | `ros2 launch my_limo_planner localization_real.launch.py` |
| 3 | RViz에서 **2D Pose Estimate**로 로봇 위치와 방향 찍기 | |
| 4 | 글로벌 경로 발행 | `ros2 run my_limo_planner global_path_publisher --ros-args -p csv_path:=$HOME/Documents/limo_final/src/Raceline-Optimization/outputs/real_map2_ring/traj_race_cl.csv` |
| 5a | 글로벌 경로만 따라가기 | `ros2 run my_limo_planner pure_pursuit_global --ros-args -p max_speed:=1.0` |
| 5b | 장애물 회피하며 따라가기 (창 두 개) | `ros2 run my_limo_planner obstacle_dwa`<br>`ros2 run my_limo_planner pure_pursuit --ros-args -p max_speed:=1.0` |

- 5a와 5b는 동시에 켜지 않습니다. 둘 다 `/cmd_vel`을 보냅니다.
- 코드로 움직이려면 `/limo_status`의 `control_mode`가 1이어야 합니다. RC 리모컨은 끕니다.
  ```bash
  ros2 topic echo --once /limo_status --field control_mode
  ```
- 다른 지도로 위치 추정: `ros2 launch my_limo_planner localization_real.launch.py map:=/절대경로/지도.yaml`

### RViz 설정

- **Fixed Frame**: `map`
- **Map** 표시: Durability Policy를 `Transient Local`로 둡니다. 안 그러면 지도가 안 보입니다.
- **LaserScan** `/scan`: Reliability Policy를 `Best Effort`로 둡니다.
- 회피 경로를 보려면 **Add → By topic → `/local_path` (Path)**를 추가합니다.
- 노란 선이 지도 밖으로 뻗어 나가는 것은 TF 표시(map → odom → base_link 연결선)입니다.
  로컬 경로가 아닙니다.

### LIMO IP 찾기

IP는 날마다 바뀔 수 있습니다. LIMO 화면의 터미널에서 `hostname -I`를 실행하면 맨 앞에 나오는
IPv4 주소(예: `10.154.239.50`)가 LIMO IP입니다. `172.17.0.1`은 도커용 내부 주소라서 쓰지 않고,
`2001:...`은 IPv6 주소입니다. 노트북에서 `ping <IP>`로 확인한 뒤 `limo pro <IP>`로 접속합니다.

## 장애물 탐지 거리

| 단계 | 파일 / 변수 | 거리 | 하는 일 |
|---|---|---|---|
| 발견 | `pure_pursuit.py` `show_dist` | 글로벌 경로를 따라 앞 **2.5 m** | 경로에서 0.25 m(`block_margin`) 안에 지도에 없는 라이다 점이 3개 이상이면 DWA 회피 경로로 바꿈 |
| 회피 경로 | `obstacle_dwa.py` `horizon` | 경로 길이 **2.5 m**, 로봇 주변 3.0 m 안의 점 | 장애물과 안 부딪히는 후보 경로를 고름. 몸체(반지름 0.12 m)와 0.10 m보다 가까우면 충돌, 0.30 m보다 가까우면 감점 |
| 긴급 정지 | `pure_pursuit.py` `brake_time` 등 | 앞 **0.39~0.87 m** (0.2 m/s 이하 0.39, 1 m/s 0.87) | 차 앞 폭 ±0.13 m 상자에 점이 2개 이상이면 정지. 1초 넘게 막히면 후진 복구 |

`show_dist`와 `horizon`은 같은 값으로 맞춥니다. 탐지 거리를 4 m에서 2.5 m로 줄여도 박스 앞
1.1~1.2 m에서 피하기 시작하는 것은 같았습니다(시뮬레이션). 대신 멀리 있는 물건이나 위치 오차 때문에
일찍 회피 모드로 바뀌는 일이 줄어듭니다.

## 진단 도구 (`tools/`)

모두 LIMO 안에서 실행합니다. `odom_scale_test.py`만 로봇을 움직입니다.

| 파일 | 하는 일 | 사용법 |
|---|---|---|
| `scan_fit.py` | 지금 AMCL 위치에서 스캔이 지도 벽에 얼마나 맞는지 점수를 냅니다. `--search`는 지도 전체에서 가장 잘 맞는 위치를 찾아 줍니다(약 20초). AMCL이 길을 잃었을 때 2D Pose Estimate를 찍을 위치로 씁니다. | `python3 scan_fit.py ../maps/real_map2.yaml [--search]` |
| `lap_yaw_check.py` | 몇 바퀴 도는 동안 EKF, IMU, 바퀴 오도메트리, AMCL이 각각 몇 도 돌았다고 하는지 기록합니다. 한 바퀴는 360°여야 합니다. | `python3 lap_yaw_check.py 180 > /tmp/lap.log` |
| `odom_scale_test.py` | **로봇이 움직입니다.** 0.2 m/s로 3초 직진한 뒤, 오도메트리 거리를 라이다(정면 빔, 스캔 전체 ICP)와 비교합니다. 앞이 1.1 m 이상 비어 있어야 시작합니다. | `python3 odom_scale_test.py 0.2 3.0` |
| `drift_log.py` | 주행하는 동안 5초마다 AMCL 위치, 오도메트리로만 계산한 위치, 근처에서 지도와 가장 잘 맞는 위치를 비교합니다. AMCL과 오도메트리 중 어느 쪽이 틀어지는지 봅니다. 2D Pose Estimate를 찍은 직후, 로봇이 서 있을 때 켭니다. | `python3 drift_log.py ../maps/real_map2.yaml 900 > ~/drift.log` |

`scan_fit.py` 점수는 벽 0.10 m / 0.20 m 안에 든 스캔 점의 비율입니다.
지도에 없는 물건이 적으면 60% / 80% 이상이 정상입니다.

## 작업 기록: 2026-12-09 (새 LIMO PRO, IP 192.168.204.50)

### 준비
- 저장소를 LIMO의 `~/Documents/limo_final`에 받고, `limo_base` Ackermann 오도메트리 패치를 적용했습니다.
- 위치 추정과 글로벌 경로 주행(`pure_pursuit_global`)이 동작하는 것을 확인했습니다.

### DWA와 pure_pursuit 수정 (`db2d015`)
| 문제 | 원인 | 수정 |
|---|---|---|
| 장애물을 전혀 못 봄 | YDLidar는 `/scan`을 BEST_EFFORT로 보내는데 노드가 기본(RELIABLE) QoS로 구독해서 한 개도 못 받음 | `qos_profile_sensor_data`로 구독 |
| 라이다 위치가 Gazebo 값 | Gazebo는 0.1236 m, 실제 LIMO URDF는 0.103 m | `laser_x` 파라미터(기본 0.103) |
| 회피를 너무 크게, 일찍 함 | 후보 경로가 넓고 길었음 | 옆 이동 ±0.8 m, 이동 구간 0.6~1.3 m, 유지 0~0.8 m로 줄이고, 비키기 전 직진 구간 추가 |
| 벽 바로 앞에서야 피하고 거의 박은 뒤 멈춤 | 직진 구간을 1.5 m까지 허용했더니 항상 가장 늦게 비키는 후보를 고름 | 직진 구간 최대 0.5 m. 긴급 정지 범위 `brake_time` 0.35 → 0.6 s (1 m/s에서 앞 0.62 → 0.87 m) |
| 피한 뒤 경로로 늦게 돌아오고 0.1 m 옆에 붙어서 계속 감 | 좌우 왔다 갔다 방지 감점이 옆 이동량의 모든 변화에 붙어서 "지난번 이동량 유지"가 항상 가장 쌌음 | 좌↔우가 바뀔 때만 감점. 시뮬레이션(0.3 m 박스)에서 박스 뒤 1.3 m에 경로 복귀 |

`pure_pursuit`의 `max_speed`, `min_speed`도 파라미터가 되었습니다(기본 1.0 / 0.3 m/s).

### 주행할수록 AMCL 오차가 커지는 문제
측정한 것:
- **바퀴 거리**: 직진 시험에서 오도메트리 0.604 m, 라이다 ICP 0.610 m (비율 0.99). 정확합니다.
- **회전**: 두 바퀴 동안 EKF(IMU 자이로) 721.7° / 실제 720°. 정지 상태 자이로 드리프트는 0.1°/분입니다. 정확합니다.
- **지도 축척**: 스캔을 0.85~1.15배로 바꿔 맞춰 보면 1.0배가 가장 잘 맞습니다. 정상입니다.
- **주행 중**: 세 바퀴 동안 AMCL 오차가 최대 약 1 m / 20°까지 커졌습니다.
  오도메트리만으로 계산한 위치는 0.3~0.5 m 어긋났습니다.
  근처에서 가장 잘 맞는 위치를 찾아도 지도와 평균 50%만 맞습니다.

결론: 오도메트리는 정확합니다. 연습실에 지도(12-02)에 없는 물건과 사람이 많아서
AMCL이 엉뚱한 곳에 끌려갑니다. 시험장은 벽만 있고 사람이 적으므로 연습실에 맞춰 AMCL을
더 고치지는 않았습니다.

AMCL 설정 변경 (`072bcda`, `config/amcl_real.yaml`):
- `alpha1~4` 0.1~0.2 → 0.05: 오도메트리를 더 믿습니다.
- `z_hit` 0.9 → 0.8, `z_rand` 0.1 → 0.2, `do_beamskip: true`: 지도에 없는 장애물에 덜 끌려갑니다.

### 남은 일
- **로컬 경로가 크게 도는 문제**: 마지막 주행에서 로봇은 실제로 경로에서 0.36 m 떨어져 있었습니다.
  AMCL은 0.65~0.82 m 떨어졌다고 보고 있었으므로, 크게 도는 원인의 절반은 AMCL 오차입니다.
  다음에는 RViz에 `/local_path`를 띄우고 `obstacle_dwa` 터미널의 `회피 경로: D=...` 값을 확인합니다.
  - D가 0.3~0.4 m인데 크게 돌면: AMCL 오차입니다. 2D Pose Estimate를 다시 찍습니다.
  - D가 0.6~0.8 m면: `obstacle_dwa.py`의 `soft_clear`(0.30)나 `w_clear`(3.0)를 줄이거나
    `w_offset`(1.0)을 키워서 더 가깝게 지나가게 합니다.
- **시험 날 순서**: 트랙을 새로 매핑 → 글로벌 경로 생성 → 위치 추정 → 주행.

## 작업 기록: 2026-12-12 (같은 LIMO, IP 10.154.239.50)

- 장애물 탐지 거리와 DWA 회피 경로 길이를 4.0 m → **2.5 m**로 줄였습니다(`36c41b1`). 긴급 정지는 그대로입니다.
  - 시뮬레이션(박스 폭 0.3 / 0.6 m, 속도 0.6 / 1.0 m/s): 피하기 시작하는 위치는 박스 앞 1.0~1.2 m,
    경로 복귀는 박스 뒤 1.2~1.7 m, 몸체와 박스 최소 거리는 0.09~0.10 m로 4 m일 때와 거의 같았습니다.
  - 회피 경로가 2.5 m로 짧아져도 항상 "앞이 막혔다"고 보고 감속하지 않도록, 짧은 경로 감속 기준을
    `show_dist - 0.5`(2.0 m)로 바꿨습니다.
- 실제 주행에서 괜찮은 것을 확인했습니다.
