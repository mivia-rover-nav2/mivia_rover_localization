#!/usr/bin/env bash
# Calibrate map (UWB anchors) -> lidar_map from one rover bag with LiDAR and UWB.
#
#   calibrate_uwb.sh BAG MAP.pcd OUT_DIR [RATE]
#
#   1. global_init.py: initial pose of the rover in the map, from a scan 5 s into
#      the bag (the rover must stand still at the start);
#   2. replay_lidar_localization.sh: the rover's LiDAR localization on the whole bag;
#   3. compare_uwb.py: rigid fit of the UWB track to the LiDAR one.
#
# Writes into OUT_DIR: map_to_lidar_map.yaml (copy it to
# mivia_rover_localization_bringup/config/), global_init.png (the scan over the map:
# check it), tracks.png (UWB against LiDAR), report.txt and the replay logs.
# Extra options for global_init.py can be passed in GLOBAL_INIT_ARGS, e.g.
#   GLOBAL_INIT_ARGS="--t 12" calibrate_uwb.sh ...
# Needs the workspace sourced (see README.md in this folder).
set -euo pipefail

if [ $# -lt 3 ]; then
  sed -n '2,16p' "$0" | sed 's/^# \{0,1\}//'
  exit 1
fi
BAG=$(realpath "$1")
MAP=$(realpath "$2")
OUT=$(realpath -m "$3")
RATE="${4:-1.0}"
HERE=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$OUT"

echo "=== 1/3 initial pose (global search) ==="
# shellcheck disable=SC2086
python3 "$HERE/global_init.py" --bag "$BAG" --map "$MAP" --png "$OUT/global_init.png" \
  ${GLOBAL_INIT_ARGS:-} 2>&1 | grep -v rosbag2_storage | tee "$OUT/global_init.txt"
POSE=$(grep '^INITIAL_POSE' "$OUT/global_init.txt" | cut -d' ' -f2-)
[ -n "$POSE" ] || { echo "global_init.py found no pose" >&2; exit 1; }
if grep -q WARNING "$OUT/global_init.txt"; then
  echo "Check $OUT/global_init.png before trusting the result." >&2
fi

echo "=== 2/3 LiDAR localization on the bag ==="
"$HERE/replay_lidar_localization.sh" "$BAG" "$MAP" "$OUT/lidar" "$POSE" "$RATE"

echo "=== 3/3 UWB against LiDAR ==="
python3 "$HERE/compare_uwb.py" --uwb-bag "$BAG" --loc-bag "$OUT/lidar/result" \
  --out "$OUT/map_to_lidar_map.yaml" --png "$OUT/tracks.png" 2>&1 \
  | grep -v rosbag2_storage | tee "$OUT/report.txt"

echo
echo "Result: $OUT/map_to_lidar_map.yaml"
echo "Before using it check: global_init.png (scan on the walls), the LiDAR fitness"
echo "line of report.txt (no WARNING) and tracks.png (the two tracks overlap)."
