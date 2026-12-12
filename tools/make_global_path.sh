#!/usr/bin/env bash
# Make the global path (racing line) from a map, inside the limo_raceline docker image.
#
#   tools/make_global_path.sh <map_name> [step_px] [--island]
#
#   <map_name>  maps/<map_name>.yaml in this repo, with its image (.pgm or .png) next to it
#               (a map you saved with map_saver, or the map files handed out on exam day)
#   step_px     centerline point spacing for map_converter.py (default 10; use a bigger value for big tracks)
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
STEP=10
ISLAND=0
for arg in "${@:2}"; do
    case $arg in
        --island) ISLAND=1 ;;
        *[!0-9]*) echo "unknown argument: $arg" >&2; exit 1 ;;
        *) STEP=$arg ;;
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
STEPS=""
if [ $ISLAND = 1 ]; then
    TRACK=${MAP}_ring
    STEPS="python3 make_island_track.py $MAP && "
fi
STEPS+="python3 map_converter.py $TRACK $STEP && python3 main_globaltraj_f110.py --map_name $TRACK"

echo "== $STEPS"
# --user: output files belong to you, not root
$DOCKER run --rm -v "$RO":/work --user "$(id -u):$(id -g)" limo_raceline bash -c "$STEPS"

CSV=$RO/outputs/$TRACK/traj_race_cl.csv
python3 - "$CSV" <<'EOF'
import sys
import numpy as np
xy = np.loadtxt(sys.argv[1], delimiter=',', comments='#')[:, :2]
length = np.hypot(*np.diff(np.vstack([xy, xy[:1]]), axis=0).T).sum()
print(f'\nglobal path: {sys.argv[1]}\n  {len(xy)} points, {length:.2f} m loop')
EOF
echo "run it with:"
echo "  ros2 run my_limo_planner global_path_publisher --ros-args -p csv_path:=$CSV"
