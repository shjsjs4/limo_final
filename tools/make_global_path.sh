#!/usr/bin/env bash
# Make the global path (racing line) from a map, inside the limo_raceline docker image.
#
#   tools/make_global_path.sh <map_name> [step_px] [--island]
#
#   <map_name>  maps/<map_name>.yaml in this repo, with its image (.pgm or .png) next to it
#               (a map you saved with map_saver, or the map files handed out on exam day)
#   step_px     spacing of the optimizer input points along the centerline, in map pixels. If not given,
#               tries 0.5, 1, 1.5, 2, 3 m (converted to pixels with the map resolution) and keeps the first
#               that works: a big track with a small spacing fails with "spline normals are crossed"
#               (on 0.05 m/px maps: the 12 m ring works with 0.5 m = 10 px, the 44 m sim track needs 1 m = 20 px).
#   --island    the room has no track walls, only one obstacle in the middle: first build a ring
#               track around it with make_island_track.py (practice room). Not needed for a real track.
#
# Output: src/Raceline-Optimization/outputs/<map>/traj_race_cl.csv (<map>_ring with --island)
# Needs the docker image limo_raceline (docker pull, or: sudo docker build -t limo_raceline tools/raceline_docker)
set -euo pipefail

if [ $# -lt 1 ]; then
    sed -n '2,13p' "$0"
    exit 1
fi
MAP=$1
STEP_LIST=""
ISLAND=0
for arg in "${@:2}"; do
    case $arg in
        --island) ISLAND=1 ;;
        *[!0-9]*) echo "unknown argument: $arg" >&2; exit 1 ;;
        *) STEP_LIST=$arg ;;
    esac
done

REPO=$(cd "$(dirname "$0")/.." && pwd)
RO=$REPO/src/Raceline-Optimization

YAML=$REPO/maps/$MAP.yaml
if [ ! -f "$YAML" ]; then
    echo "missing $YAML (put the map .yaml and its image in $REPO/maps/)" >&2
    exit 1
fi
# The yaml's "image:" may name a file with another name or a .png; map_converter.py wants
# maps/<map>.pgm or .png, so copy the image under that name and point the copied yaml at it.
IMAGE=$(sed -n 's/^image: *//p' "$YAML" | tr -d "\"'\r" | sed 's/ *$//')
case $IMAGE in
    /*) IMG_PATH=$IMAGE ;;
    *)  IMG_PATH=$REPO/maps/$IMAGE ;;
esac
EXT=${IMAGE##*.}
if [ ! -f "$IMG_PATH" ]; then
    echo "maps/$MAP.yaml points to image '$IMAGE', but $IMG_PATH does not exist" >&2
    exit 1
fi
case $EXT in
    pgm|png) ;;
    *) echo "map image must be .pgm or .png, got '$IMAGE'" >&2; exit 1 ;;
esac
if [ -z "$STEP_LIST" ]; then
    RES=$(sed -n 's/^resolution: *//p' "$YAML" | tr -d "\r ")
    STEP_LIST=$(python3 -c "import sys; r = float(sys.argv[1]); print(' '.join(str(max(2, round(m / r))) for m in (0.5, 1, 1.5, 2, 3)))" "$RES")
    echo "== map resolution ${RES} m/px -> trying spacings (px): $STEP_LIST"
fi
rm -f "$RO/maps/$MAP.pgm" "$RO/maps/$MAP.png"
cp "$IMG_PATH" "$RO/maps/$MAP.$EXT"
sed "s|^image:.*|image: $MAP.$EXT|" "$YAML" > "$RO/maps/$MAP.yaml"

# The wego user is not in the docker group, so docker needs sudo on the LIMO.
DOCKER=docker
if ! docker info >/dev/null 2>&1; then
    DOCKER="sudo docker"
fi
if ! $DOCKER image inspect limo_raceline >/dev/null 2>&1; then
    echo "docker image limo_raceline not found. Build it first:" >&2
    echo "  sudo docker build -t limo_raceline $REPO/tools/raceline_docker" >&2
    exit 1
fi

TRACK=$MAP
PRE=""
if [ $ISLAND = 1 ]; then
    TRACK=${MAP}_ring
    PRE="python3 make_island_track.py $MAP && "
fi
CSV=$RO/outputs/$TRACK/traj_race_cl.csv
LOG=$(mktemp)
trap 'rm -f "$LOG"' EXIT

# Car width for the optimizer (f110.ini width_opt 0.7 m, safety distance included). If a narrow track makes the
# optimizer fail with "Problem not solvable", retry with a narrower width: less room to the walls, but a path.
WIDTHS="0 0.6 0.5"      # 0 = the f110.ini value
ok=0
WOPT=0
for STEP in $STEP_LIST; do
    for WOPT in $WIDTHS; do
        rm -f "$CSV"     # never report a path left over from an earlier run
        WARG=""
        [ "$WOPT" != 0 ] && WARG=" --width_opt $WOPT"
        STEPS="${PRE}python3 map_converter.py $TRACK $STEP && python3 main_globaltraj_f110.py --map_name $TRACK$WARG"
        echo "== spacing ${STEP}px: $STEPS"
        # --user: output files belong to you, not root
        if $DOCKER run --rm -v "$RO":/work --user "$(id -u):$(id -g)" limo_raceline bash -c "$STEPS" 2>&1 | tee "$LOG" \
                && [ -f "$CSV" ]; then
            ok=1
            break 2
        fi
        if grep -q "Problem not solvable" "$LOG"; then
            echo "== the track is too narrow for this car width, trying a narrower one"
            continue
        fi
        break
    done
    if grep -q "spline normals are crossed" "$LOG"; then
        echo "== spacing ${STEP}px is too fine for this track, trying a bigger one"
        continue
    fi
    break            # any other error: retrying with another spacing will not help
done
if [ $ok = 0 ]; then
    echo "== failed to make the global path (see the error above)" >&2
    if [ $ISLAND = 0 ]; then
        echo "== 트랙 벽 없이 가운데 장애물 하나만 있는 지도(연습실)라면 --island 를 붙이세요:" >&2
        echo "     tools/make_global_path.sh $MAP --island" >&2
    fi
    exit 1
fi
# Mark this map as the newest one, so localization_real.launch.py (which uses the newest maps/*.yaml)
# loads the same map this path was made from, even if other map files in maps/ look newer.
touch "$YAML" "$IMG_PATH"
python3 - "$CSV" <<'EOF'
import sys
import numpy as np
xy = np.loadtxt(sys.argv[1], delimiter=',', comments='#')[:, :2]
length = np.hypot(*np.diff(np.vstack([xy, xy[:1]]), axis=0).T).sum()
# tightest turn: circle through each point and its neighbours
a, b, c = np.roll(xy, 1, 0), xy, np.roll(xy, -1, 0)
sides = np.hypot(*(b - a).T) * np.hypot(*(c - b).T) * np.hypot(*(a - c).T)
area2 = np.abs((b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (b[:, 1] - a[:, 1]) * (c[:, 0] - a[:, 0]))
radius = 1.0 / max((2 * area2 / np.maximum(sides, 1e-9)).max(), 1e-9)
print(f'\nglobal path: {sys.argv[1]}\n  {len(xy)} points, {length:.2f} m loop, tightest turn radius {radius:.2f} m')
LIMO_MIN_RADIUS = 0.54   # full steering lock, curvature tan(0.42)/0.24 = 1.86
if radius < LIMO_MIN_RADIUS:
    print(f'  WARNING: tighter than the LIMO can turn ({LIMO_MIN_RADIUS} m). It will cut that corner; '
          'drive slowly there and watch the walls.')
EOF
if [ "$WOPT" != 0 ]; then
    echo "  NOTE: narrow track, made with car width ${WOPT} m instead of 0.7 m: the path runs closer to the walls."
    echo "        Start slowly (max_speed:=0.5) and watch the narrow parts."
fi
echo "  (spacing ${STEP}px) drive.launch.py uses the newest path, so just run:"
echo "  ros2 launch my_limo_planner drive.launch.py"
