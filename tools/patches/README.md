# limo_base Ackermann 오도메트리 패치

`limo_base_ackermann_odom.patch`는 LIMO 본체의 조교 워크스페이스(`~/wego_ws`)에 있는
`limo_base` 드라이버를 고칩니다. 이 저장소가 아니라 **LIMO 안에서** 적용합니다.

## 왜 필요한가

wego의 `limo_base` 드라이버는 4WD 차동 모드와 메카넘 모드에서만 오도메트리를 계산합니다.
LIMO가 **Ackermann 모드**이면 `/odom`을 보내지 않습니다. 그러면 EKF가 IMU 가속도만 적분해서,
로봇이 가만히 있어도 위치가 초당 약 0.4 m씩 밀리고 SLAM 지도가 끝없이 커집니다.

패치는 `publishOdometry()`에 Ackermann 모드 처리를 추가합니다. 로봇이 보고하는 조향각으로
자전거 모델을 써서 회전을 계산합니다. 이 계산은 회전을 1.5~2배 크게 잡기 때문에,
`bringup_real.launch.py`의 EKF(`config/ekf_real.yaml`)는 `/odom`에서 전진 속도만 쓰고
회전은 IMU 자이로에서 가져옵니다.

## 1. 패치가 필요한지 확인

LIMO를 **Ackermann 모드**로 두고 bringup을 켠 상태에서 LIMO 안에서 실행합니다.

```bash
ros2 topic echo --once /limo_status --field motion_mode   # 1 = Ackermann
ros2 topic hz /odom                                       # 약 50 Hz면 이미 나오는 것
```

| `motion_mode` | `/odom` | 할 일 |
|---|---|---|
| 1 | 약 50 Hz로 나옴 | **패치하지 않습니다.** 이미 처리되는 드라이버이거나 패치가 적용된 상태입니다. |
| 1 | 안 나옴. bringup 로그에 `Invalid motion mode` 경고가 반복됨 | 아래 2~4단계를 진행합니다. |
| 0 (4WD 차동) | 나옴 | 패치는 필요 없지만 시험은 Ackermann 모드로 해야 합니다. |

이미 패치했는지는 파일로도 확인할 수 있습니다. 1이 나오면 이미 적용된 상태입니다.

```bash
grep -c "Ackermann odometry (added for limo_final)" ~/wego_ws/src/limo_ros2/limo_base/src/limo_driver.cpp
```

**두 번 적용하면 안 됩니다.** `patch`는 이미 패치된 파일에도 오류 없이 한 번 더 적용되고,
그러면 `case MODE_ACKERMANN`이 중복되어 빌드가 실패합니다.

## 2. 이 저장소를 LIMO에 받기

```bash
cd ~/Documents
git clone https://github.com/shjsjs4/limo_final.git     # 이미 있으면: cd limo_final && git pull
```

저장소가 비공개라서 LIMO에서는 GitHub 아이디와 Personal Access Token을 물을 수 있습니다.
토큰이 없으면 노트북에서 `limo pro <IP>`로 접속한 뒤 SSH로 파일을 옮깁니다.

## 3. 패치 적용과 빌드

```bash
cd ~/wego_ws/src/limo_ros2
cp limo_base/src/limo_driver.cpp limo_base/src/limo_driver.cpp.orig     # 원본 백업
patch -p1 --dry-run < ~/Documents/limo_final/tools/patches/limo_base_ackermann_odom.patch   # 시험
patch -p1 < ~/Documents/limo_final/tools/patches/limo_base_ackermann_odom.patch
cd ~/wego_ws && source /opt/ros/humble/setup.bash
colcon build --packages-select limo_base
```

`--dry-run`에서 `FAILED`가 나오면 멈춥니다. 드라이버가 다른 버전이라 패치가 맞지 않는 것입니다.
`--dry-run`은 이미 패치된 파일을 걸러 주지 못하므로, 적용 전에 1단계의 `grep` 확인을 꼭 합니다.

이 저장소의 패키지도 빌드합니다.

```bash
cd ~/Documents/limo_final && colcon build --packages-select my_limo_planner
```

## 4. 확인

bringup이 켜져 있었다면 Ctrl+C로 끄고 이 저장소의 bringup으로 다시 켭니다.

```bash
ros2 launch my_limo_planner bringup_real.launch.py
```

다른 창에서 `/odom`이 약 50 Hz로 나오는지, 로봇이 가만히 있을 때 위치가 0 근처에 머무는지 확인합니다.

```bash
ros2 topic hz /odom
ros2 run tf2_ros tf2_echo odom base_link
```

## 되돌리기

```bash
cd ~/wego_ws/src/limo_ros2/limo_base/src
cp limo_driver.cpp.orig limo_driver.cpp
cd ~/wego_ws && colcon build --packages-select limo_base
```
