#!/usr/bin/env bash
# Patch and rebuild the LIMO driver (limo_base) so it publishes /odom in Ackermann mode. Run on the LIMO.
#
#   tools/patch_limo_base.sh
#
# Safe to run any number of times: it checks for the patch first and never applies it twice.
#   - already patched and built  -> does nothing
#   - already patched, not built -> builds limo_base
#   - not patched                -> backs up limo_driver.cpp as .orig, patches, builds limo_base
#   - the patch does not fit     -> changes nothing (another driver version; check /odom by hand)
# Details and how to undo: tools/patches/README.md. Restart bringup afterwards.
set -euo pipefail

REPO=$(cd "$(dirname "$0")/.." && pwd)
PATCH=$REPO/tools/patches/limo_base_ackermann_odom.patch
WS=${WEGO_WS:-$HOME/wego_ws}
SRC=$WS/src/limo_ros2
CPP=$SRC/limo_base/src/limo_driver.cpp
BIN=$WS/install/limo_base/lib/limo_base/limo_base
MARK="Ackermann odometry (added for limo_final)"

if [ ! -f "$CPP" ]; then
    echo "[patch] $CPP not found. Is the driver workspace somewhere else? Run: WEGO_WS=<path> $0" >&2
    exit 1
fi

if grep -q "$MARK" "$CPP"; then
    echo "[patch] driver is already patched"
    if [ -f "$BIN" ] && [ "$BIN" -nt "$CPP" ]; then
        echo "[patch] and already built. Nothing to do."
        exit 0
    fi
else
    cd "$SRC"
    if ! patch -p1 --dry-run --silent < "$PATCH" >/dev/null; then
        echo "[patch] the patch does not fit this driver version; nothing was changed." >&2
        echo "[patch] With bringup running in Ackermann mode, check: ros2 topic hz /odom" >&2
        echo "[patch] If /odom is ~50 Hz this driver already handles Ackermann and needs no patch." >&2
        exit 1
    fi
    [ -f "$CPP.orig" ] || cp "$CPP" "$CPP.orig"
    patch -p1 --silent < "$PATCH"
    echo "[patch] patched (original saved as limo_driver.cpp.orig)"
fi

echo "[patch] building limo_base (about 1-2 min)..."
cd "$WS"
set +u
source /opt/ros/humble/setup.bash
set -u
colcon build --packages-select limo_base
echo "[patch] done. Restart bringup: ros2 launch my_limo_planner bringup_real.launch.py"
