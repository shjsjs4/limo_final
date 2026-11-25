# LIMO 작업용 터미널 환경 (LIMO PRO 본체, LIMO 1 컨테이너 공통)
# `limo pro`, `limo 1` 로 접속하면 새 창마다 자동으로 불러옵니다.
# 직접 쓰려면: bash --rcfile <limo_final 경로>/tools/limo_env.bash -i

# 원래 터미널 설정을 먼저 불러옵니다.
[ -f ~/.bashrc ] && source ~/.bashrc

# ROS2 Humble이 아직 없으면 불러옵니다 (LIMO 1 컨테이너의 root 계정 등).
command -v ros2 >/dev/null 2>&1 || source /opt/ros/humble/setup.bash

# 조교 bringup 워크스페이스(wego 패키지)가 있으면 불러옵니다.
for f in /home/*/Documents/limo_basic_ws/install/setup.bash /home/*/Documents/limo_ws/install/setup.bash; do
    [ -f "$f" ] && source "$f" && break
done

# LIMO의 기본값(1)은 노트북 RViz와 통신을 막으므로 끕니다.
export ROS_LOCALHOST_ONLY=0

# 공용 Wi-Fi에서는 다른 팀과 섞이지 않게 주석을 풀고 팀 번호를 쓰세요.
# export ROS_DOMAIN_ID=17

# 이 저장소의 빌드 결과를 불러오고 저장소 폴더에서 시작합니다.
LIMO_WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
[ -f "$LIMO_WS/install/setup.bash" ] && source "$LIMO_WS/install/setup.bash"
cd "$LIMO_WS" || true

echo "[limo] ROS_LOCALHOST_ONLY=$ROS_LOCALHOST_ONLY ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} 폴더=$LIMO_WS"
