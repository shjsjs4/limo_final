# limo_final: 실제 LIMO PRO 주행

실제 LIMO PRO(Ackermann 모드)로 주어진 지도 위에서 위치를 추정하고,
글로벌 경로(레이싱 라인)를 pure pursuit로 따라가며 DWA로 장애물을 피합니다.
명령은 모두 **LIMO 안에서** 실행합니다. 저장소 위치는 `~/Documents/limo_final`입니다.

## 시험 날 체크리스트 (아무것도 없는 LIMO에서)

**준비물**: 인터넷 되는 와이파이, LIMO `wego` 계정 비밀번호(sudo용), 받은 지도 파일(`.yaml` + `.pgm` 또는 `.png`).

**규칙**: 터미널은 모두 **LIMO 화면에서** 열고 메뉴에서 **1번(Global Environment)**을 고릅니다.
노트북 원격 창과 섞어 쓰면 `ROS_LOCALHOST_ONLY` 값(원격 0, LIMO 화면 1)이 달라져서 노드끼리 서로를 못 봅니다.
그러면 2D Pose Estimate를 찍어도 위치를 못 잡고 RViz에 TF가 안 나옵니다(12-12에 겪음).

### 1. 설치 (한 터미널에서 차례로, 5분 정도)

```bash
# ① 저장소 받기 (public이라 토큰 필요 없음)
cd ~/Documents && git clone https://github.com/shjsjs4/limo_final.git && cd limo_final

# ② 드라이버 패치: Ackermann 모드에서 /odom이 나오게 함. 이미 돼 있으면 알아서 넘어감 (1~2분)
tools/patch_limo_base.sh

# ③ 우리 패키지 빌드
colcon build --packages-select my_limo_planner && source install/setup.bash

# ④ 경로 최적화 도커 이미지 받기 (sudo 비밀번호 입력, 1~3분, 348 MB)
sudo docker pull shjsjs4/limo_raceline:latest && sudo docker tag shjsjs4/limo_raceline:latest limo_raceline
```

④가 `authentication required - incorrect username or password`로 실패하면, 앞 사람이 리모에 남긴 Docker 로그인 정보가 틀린 것입니다.
로그인 정보만 지우고 ④를 다시 합니다. 깔린 이미지는 지워지지 않습니다.
```bash
sudo docker logout
```

④가 다른 이유로 안 되면 저장소의 Dockerfile로 그 자리에서 만듭니다(약 4분 20초):
`sudo docker build -t limo_raceline tools/raceline_docker`

### 2. 지도 넣고 글로벌 경로 만들기

```bash
# ⑤ 받은 지도 두 파일을 maps/에 복사 (USB라면 예: /media/wego/<USB이름>/) drag and drop도 가능
cp <받은지도>.yaml <받은지도 이미지> ~/Documents/limo_final/maps/

# ⑥ 경로 생성. 지도 이름 = .yaml을 뺀 파일 이름
tools/make_global_path.sh <지도이름>
```

- 마지막에 `global path: ... N points, X m loop`가 나오면 성공입니다.
- 경로 입력 점 간격은 0.5 → 1 → 1.5 → 2 → 3 m 순서로 알아서 시도합니다(지도 해상도로 픽셀 수를 계산).
  트랙이 크면 촘촘한 간격에서 `spline normals are crossed`로 실패하기 때문입니다.
  0.05 m/px 지도에서 12 m 연습실 링은 0.5 m(10px), 44 m 시뮬레이션 트랙은 1 m(20px)에서 성공했습니다.
  지도 해상도 0.025 / 0.05 / 0.1 m/px 모두 시험해서 거의 같은 경로가 나왔습니다(서로 0.4 m 이내).
  간격을 픽셀로 직접 정하려면 숫자를 붙입니다: `tools/make_global_path.sh <지도이름> 40`
- 끝에 가장 급한 커브의 회전반경이 나옵니다. LIMO 최소 회전반경(0.54 m)보다 작으면 경고가 나옵니다.
  그 커브에서는 경로를 그대로 못 따라가니 속도를 낮추고(`max_speed:=`) 벽을 잘 봅니다.
- `중심선이 고리 모양이 아닙니다` / `중심선이 N점뿐입니다`는 지도가 닫힌 트랙으로 인식되지 않는다는 뜻입니다.
  간격 숫자와는 상관없습니다. 받은 지도 파일과 이름이 맞는지 확인합니다.
- 트랙 벽 없이 가운데 장애물 하나만 있는 지도(연습실 `real_map2` 등)는 `--island`를 붙여야 합니다.
  안 붙이면 `중심선이 50px 건너뜁니다`처럼 실패하고, 스크립트가 `--island`를 붙인 명령을 알려줍니다.
  리허설: `tools/make_global_path.sh exam_map --island`
- yaml 안의 이미지 이름이 파일 이름과 달라도, 이미지가 `.png`여도 됩니다.
- 기말 트랙(공지 기준 약 8 m × 22 m, 최소 폭 1 m)과 비슷한 지도로 시험해 봤습니다. 예제 매핑 이미지를 0.05 m/px 지도로 바꾼 것과
  30 m × 20 m 가짜 트랙 8종(검은 점, 벽 틈, 한 구간만 넓거나 좁음)에서 모두 경로가 나왔습니다(한 지도에 2초 정도). 양쪽에 벽이 있는 트랙이라 `--island`는 붙이지 않습니다.
  22 m × 8 m 안팎의 다른 모양 4종을 0.7~1.4배 크기로 바꾼 20개 중 18개에서 경로가 나왔습니다. 안 된 2개는 가장 좁은 곳이 1 m 미만(0.66 m, 0.81 m)인 지도입니다.
  자세한 결과는 아래 작업 기록(2026-12-14)에 있습니다.
- 좁은 트랙이면 차 폭 0.7 m로는 최적화가 안 풀려서 0.6 → 0.5 m로 줄여 다시 시도합니다. 그때는
  `NOTE: narrow track, made with car width 0.6 m instead of 0.7 m`이 나옵니다. 경로가 벽에 더 가까우니 `max_speed:=0.5`로 천천히 시작합니다.

#### 경로가 끝내 안 만들어질 때: 클릭 경로(비상용)

`make_global_path.sh`가 실패하면 RViz에서 트랙을 따라 점을 찍어 경로를 만듭니다. **명령을 먼저 켜 두고** 점을 찍습니다
(명령이 켜지기 전에 찍은 점은 저장되지 않습니다). 로봇은 움직이지 않습니다.

| 순서 | 할 일 | 확인할 것 |
|---|---|---|
| ① | 터미널 A, B에서 브링업, 로컬라이제이션 켜기 (아래 3. 주행의 A, B와 같음) | RViz에 받은 지도가 보이는지 |
| ② | 터미널 C에서 `cd ~/Documents/limo_final && python3 tools/click_path.py maps/<지도이름>.yaml` | `Click points along the middle of the track...` 안내가 나오는지 |
| ③ | RViz 위 도구 막대에서 **Publish Point** 고르기 | |
| ④ | 트랙 **가운데**를 **달릴 순서대로(기말: 시계방향)** 1~2 m마다 한 바퀴 클릭 (커브는 촘촘히, 벽에서 멀리) | 찍을 때마다 터미널에 `point N: x=... y=...`, RViz에 자홍색 선(Click Path) |
| ⑤ | 잘못 찍었으면 터미널 C에서 `u` + Enter (마지막 점 취소), 처음부터는 `c` + Enter | `undo -> N points` |
| ⑥ | 한 바퀴 다 찍었으면 터미널 C에서 **Enter** | `saved .../outputs/click_path/traj_race_cl.csv`, 경고가 없는지 |
| ⑦ | 경고가 나오면 ② 부터 다시 (그 근처를 트랙 가운데 쪽으로, 커브는 더 넓게) | |
| ⑧ | 3. 주행으로: 2D Pose Estimate → `scan_fit.py --fix` → `drive.launch.py max_speed:=0.5` | `[drive] 글로벌 경로:`가 `outputs/click_path/...`인지 |

- 경고: 벽에서 0.25 m보다 가까운 곳, LIMO가 못 도는 급한 커브(반경 0.54 m 미만).
- 기본 방향으로 **클릭한 순서대로** 달립니다. 그래서 클릭 경로에는 `direction:=1`을 **붙이지 않습니다**(시계방향으로 찍었으면 시계방향으로 달림).
  반대로 돌면 그때만 `drive.launch.py direction:=1`.
- 2D Pose Estimate는 점 찍기와 상관없습니다(점은 지도 좌표로 저장). 주행 전에만 맞추면 됩니다.
- `q` + Enter = 저장 안 하고 끝. 최적화된 레이싱 라인이 아니라 클릭한 점을 부드럽게 이은 경로입니다.

### 3. 주행 (터미널 3개)

새 터미널마다 메뉴 1번을 고르고 이 줄을 먼저 실행합니다.

```bash
source ~/Documents/limo_final/install/setup.bash
```

| 터미널 | 명령 | 확인할 것 |
|---|---|---|
| A | `ros2 launch my_limo_planner bringup_real.launch.py` | |
| B | `ros2 launch my_limo_planner localization_real.launch.py` | 출력된 `[localization] 지도:`가 받은 지도인지. RViz가 자동으로 뜨면 **2D Pose Estimate** 찍기 |
| C | `cd ~/Documents/limo_final && python3 tools/scan_fit.py maps/<지도이름>.yaml --fix` | **위치 보정.** `SENT`가 나오고, RViz에서 빨간 라이다 점이 벽에 겹치는지 |
| C | `ros2 launch my_limo_planner drive.launch.py direction:=1` | 출력된 `[drive] 글로벌 경로:`가 받은 지도의 경로인지. **시계방향**으로 출발하는지 |

**위치 보정(`--fix`)은 꼭 합니다.** 2D Pose Estimate를 손으로 찍으면 0.3~1.7 m씩 어긋납니다(12-13 리허설).
통로가 1 m 남짓이라 이만큼 틀리면 차가 벽으로 가서 긴급 정지와 후진만 반복합니다.
- 2D Pose Estimate는 대충(0.5 m, 20° 안쪽) 찍고, **LIMO에서 1 m 이상 떨어진 다음** 실행합니다. 사람 다리가 스캔에 찍히면 점수가 떨어집니다.
- 찍은 위치 근처(0.6 m / 25°, 안 되면 1.5 m / 45°)에서 스캔이 지도 벽에 가장 잘 맞는 위치를 찾아, **0.10 m 안 80% 이상**일 때만 AMCL에 보냅니다(2초 안쪽). 로봇은 움직이지 않습니다.
- `NOT SENT`가 나오면 2D Pose Estimate를 실제 위치에 더 가깝게 다시 찍고 다시 실행합니다.
- 근처에서만 찾는 이유: 대칭인 트랙은 반대편(거울) 위치도 비슷하게 맞기 때문입니다.

- RC 리모컨은 끄고 출발합니다. 코드로 안 움직이면 `control_mode`가 1인지 확인합니다:
  `ros2 topic echo --once /limo_status --field control_mode`
- **기말 트랙은 시계방향(12-16 조교 공지)이라 `direction:=1`을 꼭 붙입니다.** 안 붙이면(기본 `-1`) 반시계로 달립니다.
  `make_global_path.sh`가 만든 경로는 항상 시계방향 순서로 저장되고, `direction:=1`은 그 순서대로 달립니다.
  RViz에서 거꾸로 가면 C를 Ctrl+C로 끄고 `direction:=-1`로 다시 켭니다.
- 속도: `... drive.launch.py max_speed:=0.8` (기본 1.0 m/s, 곡률 감속 하한 `min_speed` 기본 0.3)
- 회피 없이 글로벌 경로만 따라가기: `... drive.launch.py avoid:=false`
- 위치가 맞는지 점수만 보기: `python3 tools/scan_fit.py maps/<지도이름>.yaml` (벽 0.10 m 안 60%, 0.20 m 안 80% 이상이면 좋음)
- 출발: C에 `ros2 launch my_limo_planner drive.launch.py direction:=1` 명령을 **입력만 해 두고**, 조교님의 "출발" 구호에 맞춰 Enter를 누릅니다. 출발 뒤에는 키보드, 마우스를 만지지 않습니다.
- 2D Pose Estimate와 `--fix`는 출발 전에만 합니다. 멈췄다가 다시 시작할 때 위치를 다시 넣으면 패널티입니다(경기 규정).

### 4. 경기 끝나고 지우기 (규정: 경기 뒤 5분 안에 Docker와 코드 제거)

모든 터미널을 Ctrl+C로 끈 다음, 한 터미널에서 실행합니다.

```bash
# ① 드라이버 패치 되돌리기 (우리가 패치했을 때만 .orig가 있음, 1~2분)
cd ~/wego_ws/src/limo_ros2/limo_base/src && [ -f limo_driver.cpp.orig ] && cp limo_driver.cpp.orig limo_driver.cpp && rm limo_driver.cpp.orig && cd ~/wego_ws && colcon build --packages-select limo_base

# ② Docker 이미지 지우기 (sudo 비밀번호 입력)
sudo docker rmi -f limo_raceline shjsjs4/limo_raceline:latest

# ③ 코드 지우기 (받은 지도, 만든 경로도 같이 지워짐)
cd ~ && rm -rf ~/Documents/limo_final
```

- ①은 조교님이 드라이버도 원래대로 돌려 달라고 할 때만 합니다. `.orig`가 없으면(원래 패치돼 있던 기체) 아무것도 하지 않습니다.
- 확인: `sudo docker images`에 `limo_raceline`이 없고, `ls ~/Documents`에 `limo_final`이 없으면 끝입니다.

## 명령이 알아서 고르는 파일

| 명령 | 기본으로 쓰는 것 | 직접 정하려면 |
|---|---|---|
| `localization_real.launch.py` | `maps/`에서 가장 최근에 넣은(수정한) `.yaml` | `map:=/절대경로/지도.yaml` |
| `drive.launch.py` | `tools/make_global_path.sh`가 가장 최근에 만든 `src/Raceline-Optimization/outputs/<지도>/traj_race_cl.csv` | `csv:=/절대경로/traj_race_cl.csv` |

둘 다 시작할 때 어떤 파일을 쓰는지 출력합니다. `drive.launch.py`는 `global_path_publisher`, `obstacle_dwa`, `pure_pursuit`
(`avoid:=false`면 `pure_pursuit_global`)를 한 번에 켜고, `direction` 값을 모든 노드에 똑같이 넘깁니다.

### RViz

`localization_real.launch.py`를 LIMO 화면에서 켜면 RViz가 설정 파일 [rviz/exam.rviz](src/my_limo_planner/rviz/exam.rviz)로 함께 뜹니다.
지도, 로봇 모델, 라이다(빨강), 글로벌 경로(초록), DWA 회피 경로(주황), AMCL 위치(파랑 화살표)가 미리 켜져 있습니다.
노트북에서 ssh로 켜면 LIMO에 화면이 없어서 RViz를 띄우지 않습니다(`rviz:=true/false`로 바꿀 수 있음).
노트북에서는 `rviz2 -d <저장소>/src/my_limo_planner/rviz/exam.rviz`로 같은 화면을 씁니다.

직접 설정할 때 주의할 점:
- **Map** 표시는 Durability Policy를 `Transient Local`로, **LaserScan** `/scan`은 Reliability Policy를 `Best Effort`로 둡니다.
- TF 표시에서 지도 밖으로 뻗는 노란 선은 map → odom → base_link 연결선입니다. 로컬 경로가 아닙니다.

### 노트북에서 원격으로 연습할 때

LIMO IP는 날마다 바뀔 수 있습니다. LIMO 화면의 터미널에서 `hostname -I`를 실행하면 맨 앞의
IPv4 주소(예: `10.154.239.50`)가 LIMO IP입니다. `172.17.0.1`은 도커용 내부 주소이고 `2001:...`은 IPv6입니다.
노트북에서 `ping <IP>`로 확인한 뒤 `limo pro <IP>`로 접속합니다. 이때는 모든 창을 노트북에서 여세요.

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

모두 LIMO 안에서, 저장소 폴더(`~/Documents/limo_final`)에서 실행합니다. `odom_scale_test.py`만 로봇을 움직입니다.

| 파일 | 하는 일 | 사용법 |
|---|---|---|
| `patch_limo_base.sh` | 드라이버(`~/wego_ws`의 limo_base)에 Ackermann 오도메트리 패치를 확인, 적용, 빌드합니다. 몇 번 실행해도 안전합니다. 패치가 안 맞는 드라이버면 아무것도 바꾸지 않습니다. 자세한 내용과 되돌리기: [tools/patches/README.md](tools/patches/README.md) | `tools/patch_limo_base.sh` |
| `make_global_path.sh` | `maps/<지도>.yaml`로 도커(`limo_raceline`) 안에서 `map_converter.py` → `main_globaltraj_f110.py`를 돌려 글로벌 경로를 만듭니다. 간격을 안 주면 되는 간격을 알아서 찾습니다. `--island`는 벽 없이 가운데 장애물 하나만 있는 연습실용입니다. | `tools/make_global_path.sh <지도> [간격] [--island]` |
| `raceline_docker/Dockerfile` | 경로 최적화 패키지(scikit-image, quadprog, trajectory_planning_helpers, casadi)가 든 이미지. LIMO(arm64)용 빌드본이 Docker Hub `shjsjs4/limo_raceline`에 public으로 있습니다. | `sudo docker build -t limo_raceline tools/raceline_docker` |
| `click_path.py` | 비상용 글로벌 경로. RViz Publish Point로 트랙을 따라 찍은 점을 부드러운 고리로 이어 `outputs/click_path/traj_race_cl.csv`로 저장합니다. 벽과 급커브를 경고합니다. | `python3 tools/click_path.py [maps/<지도>.yaml]` |
| `scan_fit.py` | 지금 AMCL 위치에서 스캔이 지도 벽에 얼마나 맞는지 점수를 냅니다. `--fix`는 찍은 2D Pose 근처에서 가장 잘 맞는 위치를 찾아 80% 이상이면 AMCL에 보냅니다. `--search`는 지도 전체에서 찾아 후보만 보여 줍니다(약 20초, 대칭 트랙에선 거울 위치 주의). | `python3 tools/scan_fit.py maps/<지도>.yaml [--fix] [--search]` |
| `lap_yaw_check.py` | 몇 바퀴 도는 동안 EKF, IMU, 바퀴 오도메트리, AMCL이 각각 몇 도 돌았다고 하는지 기록합니다. 한 바퀴는 360°여야 합니다. | `python3 tools/lap_yaw_check.py 180 > /tmp/lap.log` |
| `odom_scale_test.py` | **로봇이 움직입니다.** 0.2 m/s로 3초 직진한 뒤, 오도메트리 거리를 라이다(정면 빔, 스캔 전체 ICP)와 비교합니다. 앞이 1.1 m 이상 비어 있어야 시작합니다. | `python3 tools/odom_scale_test.py 0.2 3.0` |
| `drift_log.py` | 주행하는 동안 5초마다 AMCL 위치, 오도메트리로만 계산한 위치, 근처에서 지도와 가장 잘 맞는 위치를 비교합니다. AMCL과 오도메트리 중 어느 쪽이 틀어지는지 봅니다. 2D Pose Estimate를 찍은 직후, 로봇이 서 있을 때 켭니다. | `python3 tools/drift_log.py maps/<지도>.yaml 900 > ~/drift.log` |

`scan_fit.py` 점수는 벽 0.10 m / 0.20 m 안에 든 스캔 점의 비율입니다.
지도에 없는 물건이 적으면 60% / 80% 이상이 정상입니다.

## 작업 기록: 2026-12-09 (새 LIMO PRO, IP 192.168.204.50)

### 준비
- 저장소를 LIMO의 `~/Documents/limo_final`에 받고, `limo_base` Ackermann 오도메트리 패치를 적용했습니다.
- 위치 추정과 글로벌 경로 주행(`pure_pursuit_global`)이 동작하는 것을 확인했습니다.

### DWA와 pure_pursuit 수정 (`2348cf5`)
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

AMCL 설정 변경 (`ff17754`, `config/amcl_real.yaml`):
- `alpha1~4` 0.1~0.2 → 0.05: 오도메트리를 더 믿습니다.
- `z_hit` 0.9 → 0.8, `z_rand` 0.1 → 0.2, `do_beamskip: true`: 지도에 없는 장애물에 덜 끌려갑니다.

### 남은 일
- **로컬 경로가 크게 도는 문제**: 마지막 주행에서 로봇은 실제로 경로에서 0.36 m 떨어져 있었습니다.
  AMCL은 0.65~0.82 m 떨어졌다고 보고 있었으므로, 크게 도는 원인의 절반은 AMCL 오차입니다.
  다음에는 RViz에 `/local_path`를 띄우고 `obstacle_dwa` 터미널의 `회피 경로: D=...` 값을 확인합니다.
  - D가 0.3~0.4 m인데 크게 돌면: AMCL 오차입니다. 2D Pose Estimate를 다시 찍습니다.
  - D가 0.6~0.8 m면: `obstacle_dwa.py`의 `soft_clear`(0.30)나 `w_clear`(3.0)를 줄이거나
    `w_offset`(1.0)을 키워서 더 가깝게 지나가게 합니다.
- **시험 날 순서**: (12-12에 바뀜) 매핑은 하지 않고 지도 파일을 받습니다. 맨 위 체크리스트를 따릅니다.

## 작업 기록: 2026-12-12 (같은 LIMO, IP 10.154.239.50)

- 장애물 탐지 거리와 DWA 회피 경로 길이를 4.0 m → **2.5 m**로 줄였습니다(`003b0ee`). 긴급 정지는 그대로입니다.
  - 시뮬레이션(박스 폭 0.3 / 0.6 m, 속도 0.6 / 1.0 m/s): 피하기 시작하는 위치는 박스 앞 1.0~1.2 m,
    경로 복귀는 박스 뒤 1.2~1.7 m, 몸체와 박스 최소 거리는 0.09~0.10 m로 4 m일 때와 거의 같았습니다.
  - 회피 경로가 2.5 m로 짧아져도 항상 "앞이 막혔다"고 보고 감속하지 않도록, 짧은 경로 감속 기준을
    `show_dist - 0.5`(2.0 m)로 바꿨습니다.
- 실제 주행에서 괜찮은 것을 확인했습니다.

### 시험 날 준비 (아무것도 없는 LIMO에서 할 수 있게)
시험 날에는 매핑 없이 지도 `.yaml`과 이미지를 받고, LIMO에는 우리 것이 하나도 없으며 노트북 원격 접속도 안 됩니다.
그래서 public GitHub와 public Docker Hub에서 받기만 하면 되게 만들었습니다.

- **저장소 public 전환**: 공개 전에 파일과 커밋 기록 전체를 검사했습니다. 비밀번호, 토큰, 키는 없었습니다.
  커밋 작성자 이메일만 GitHub 익명 주소(`...@users.noreply.github.com`)로 바꿨고, 이 때문에 커밋 번호가 모두 바뀌었습니다.
- **경로 최적화 도커** (`419986f`): LIMO에는 scikit-image, quadprog, trajectory_planning_helpers, casadi가 없습니다.
  `tools/raceline_docker/Dockerfile`에 넣었습니다. 버전은 노트북 컨테이너를 따랐습니다. 단, 그 컨테이너에 손으로 고쳐져 있던
  `np.squeeze` 한 줄과 matplotlib 3.5(3.6 이상은 `result_plots.py`가 깨짐)는 따로 맞췄습니다.
  - LIMO에서 빌드 4분 20초. LIMO에서 만든 경로가 기존 경로와 완전히 같았습니다(63점, 12.265 m, 차이 0).
  - Docker Hub `shjsjs4/limo_raceline:latest`(arm64, 348 MB)에 public으로 올렸고, 로그아웃 후 로그인 없이 pull해서 경로 생성까지 확인했습니다.
- **명령 줄이기**: `tools/patch_limo_base.sh`(패치 확인, 적용, 빌드를 한 번에), `drive.launch.py`(주행 노드 세 개를 한 번에),
  가장 최근 지도와 경로 자동 선택, RViz 설정 파일 자동 실행을 추가했습니다.
- **주행 방향 파라미터**: `path_direction`이 세 노드에 `-1`로 고정돼 있던 것을 파라미터로 바꿨습니다(`drive.launch.py direction:=`).
- **버그 수정**: `global_path_publisher`가 CSV 첫 줄을 제목 줄로 보고 버려서 첫 점이 빠졌습니다(63점 중 62점만 사용). 이제 숫자가 아닌 줄만 건너뜁니다.
- LIMO 화면에서 bringup → localization → 2D Pose Estimate → `drive.launch.py`로 주행되는 것을 확인했습니다.
- **아직 안 해 본 것**: 빈 폴더에 새로 clone해서 체크리스트를 처음부터 따라 하는 리허설.
  `patch_limo_base.sh`는 패치 안 된 원본 드라이버 파일의 복사본으로만 시험했습니다.

## 작업 기록: 2026-12-13 리허설 (다른 LIMO PRO, IP 10.154.239.62)

빈 LIMO처럼 새로 clone해서 체크리스트대로 해 봤습니다. 설치, 패치, 경로 생성은 그대로 됐고, 주행에서 문제가 나왔습니다.

- **경로를 못 따라감 → 원인은 위치.** 손으로 찍은 2D Pose가 0.3~1.7 m, 10~20° 어긋났고, AMCL이 그 틀린 위치를 확신했습니다.
  리모는 경로가 0.7~1 m 옆에 있다고 보고 핸들을 끝까지 꺾다가 벽 앞에서 긴급 정지와 후진을 반복했습니다.
  scan_fit으로 근처 최적 위치를 찾아 `/initialpose`로 넣자 점수가 18~42% → 80~90%가 됐습니다. 이걸 `scan_fit.py --fix`로 만들었습니다.
- **노트북 RViz에 라이다 점이 안 보였음**: 직접 만든 RViz의 LaserScan이 Reliable이라 `/scan`(Best Effort)을 못 받았습니다. `exam.rviz`를 쓰면 됩니다.
  노트북 RViz는 `ROS_DOMAIN_ID=14`도 맞춰야 합니다. 노트북에선 로봇 모델 파일(`/home/wego/...`)을 못 열어 에러가 나지만 무시해도 됩니다.
- **Wi-Fi 끊김**: 끊기면 ssh에서 켠 launch가 같이 죽거나, `ROS_LOCALHOST_ONLY=0`이라 LIMO 안의 nav2 bond가 끊겨
  AMCL이 비활성으로 멈췄습니다(map 좌표계 없음, 스캔 'queue is full'로 버림). 시험 날처럼 LIMO 화면(=1)에서 켜면 생기지 않습니다.
- **이 기체는 회전이 명령의 20~40%만 나왔습니다**(IMU 기준, 0.5 m/s). 끝까지 꺾어도 실제 반경 약 2 m(사양 0.54 m).
  조향이 덜 꺾이는지(뻣뻣함) IMU가 작게 재는지는 아직 못 가렸습니다. 기체마다 다를 수 있으니 받은 기체가 크게 못 돌면 `max_speed`를 낮춥니다.

## 작업 기록: 2026-12-14 (노트북, 기말 트랙 대비)

- **큰 트랙 시험**: 30 m × 20 m(한 바퀴 약 70 m) 가짜 트랙으로 `make_global_path.sh`를 돌려 `map_converter.py`의 약점 두 개를 찾아 고쳤습니다.
  트랙 안에 검은 점이 몇 개만 있어도(매핑 중 지나간 사람) 실패하던 것 → 0.4 m 미만의 떨어진 점은 지움.
  한 구간만 보통 폭의 2.5배로 넓으면 실패하던 것 → 가장 넓은 곳이 보통 폭의 1.8배를 넘으면 보통 폭 기준으로 중심선을 찾음.
- **기말 예제 매핑 이미지**(약 8 m × 22 m, 최소 폭 1 m): 예전 버전과 위 수정 모두 `중심선이 200px 건너뜁니다`로 실패했습니다.
  중심선 고리 900점은 제대로 찾았는데, 갈림길에 남은 1점이 고리 뒤에 붙어서였습니다. 고리가 닫히고 95% 이상이면 남은 점을 버리게 고쳐서,
  43 m 경로(가장 급한 커브 반경 1.11 m, 벽까지 최소 0.46 m)가 나왔습니다.
  아래 모양 시험의 수정까지 넣은 최종 코드(`68e383f`)로는 43.6 m, 가장 급한 커브 반경 1.33 m입니다.
- 연습실 링(`real_map2 --island`) 경로는 수정 전과 완전히 같습니다(차이 0).
- **비상용 `tools/click_path.py`** 추가, `exam.rviz`에 Publish Point 도구와 Click Path(자홍) 표시 추가.
  `exam.rviz`는 설치되는 파일이라 `git pull` 뒤에는 `colcon build --packages-select my_limo_planner`를 한 번 해야 반영됩니다.

### 기말 트랙과 비슷한 모양 시험 (`68e383f`)

공지된 트랙(약 22 m × 8 m, 최소 폭 1 m, 양쪽 벽과 가운데 섬)과 크기는 같고 모양이 다른 가짜 지도 4종을 만들어 시험했습니다.
모두 0.05 m/px이고 `--island` 없이 돌렸습니다. 크기를 0.7 / 0.85 / 1 / 1.2 / 1.4배로 바꿔 모두 20개입니다.

| 모양 | 특징 |
|---|---|
| A 물결 섬 | 가운데 섬이 S자로 굽어서 커브가 계속 이어짐 |
| B 홈 | 바깥 벽과 섬에 V자 홈이 있어 한두 곳이 좁아짐 |
| C 개뼈 | 가운데가 잘록하고 양 끝이 넓음(폭 차이가 큼) |
| D 매핑 같은 지도 | 예제 이미지처럼 섬 3개가 이어진 모양, 벽 점 끊김(3%)과 벽 밖으로 새는 틈 |

처음에는 20개 중 5개만 성공했습니다(D 4개, A 1.2배). 고친 것은 세 가지입니다.

- **좁은 곳에서 중심선이 끊김**(`중심선이 고리 모양이 아닙니다`): 중심선을 찾는 기준이 "가장 넓은 곳 폭의 45%"라서
  넓은 곳과 좁은 곳이 같이 있으면 좁은 곳이 지워졌습니다. 기준을 벽에서 최대 0.3 m로 묶었습니다.
- **넓은 곳에서 `spline normals are crossed`**: 경로 최적화에 넘기는 트랙 반폭을 1.2 m까지로 잘랐습니다.
  LIMO에는 그보다 넓은 공간이 필요 없습니다.
- **좁은 곳에서 `Problem not solvable`**: 차 폭 0.7 m로 풀리지 않으면 0.6, 0.5 m로 줄여 다시 시도합니다(`--width_opt`).

수정 뒤 결과(길이 / 가장 급한 커브 반경, ✗ = 실패):

| 모양 | 0.7배 | 0.85배 | 1배 | 1.2배 | 1.4배 |
|---|---|---|---|---|---|
| A | 31.9 m / 1.23 m | 38.6 / 1.66 | 45.3 / 1.99 | 55.5 / 2.00 | 65.7 / 1.06 |
| B | ✗ | ✗ | 52.3 / 1.23 (차 폭 0.6) | 62.9 / 0.95 | 73.4 / 0.91 |
| C | 30.7 / 1.32 (차 폭 0.5) | 37.8 / 1.61 | 45.2 / 1.05 | 55.2 / 0.77 | 65.9 / 0.70 |
| D | 34.7 / 1.32 | 42.0 / 1.78 | 49.5 / 1.92 | 59.9 / 1.85 | 70.0 / 1.45 |

- 18/20 성공. 가장 급한 커브도 모두 LIMO 최소 반경(0.54 m)보다 큽니다.
  경로는 모두 트랙 안에 있고, 벽까지 최소 0.39 m(B 1배)입니다. 섬 사이 틈으로 질러가는 경로는 없었습니다.
- 실패한 B 0.7배, 0.85배는 가장 좁은 곳이 0.66 m, 0.81 m로 공지된 최소 폭 1 m보다 좁은 지도입니다. 이런 트랙이면 클릭 경로를 씁니다.
- 연습실 링(`real_map2 --island`)과 30 m × 20 m 트랙 8종, 기말 예제 지도는 수정 뒤에도 모두 성공했습니다. 링 경로는 수정 전과 완전히 같습니다.
- 시험한 지도와 결과 그림은 노트북 `~/Desktop/track_tests/exam_like/`에 있습니다(저장소에는 넣지 않음).

