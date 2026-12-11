#!/usr/bin/env bash
# Replay a rover bag through the rover's LiDAR localization and record its poses.
#
#   replay_lidar_localization.sh BAG MAP.pcd OUT_DIR "X Y Z QZ QW" [RATE]
#
# Keep RATE at 1 (default) for a calibration: faster, NDT cannot keep up and skips scans.
#
# Starts mivia_rover_localization_bringup/lidar_localization.launch.py (sim time, the
# given map), seeds it with the initial pose (in lidar_map, e.g. the INITIAL_POSE line
# of global_init.py), plays /velodyne_points /tf /tf_static from BAG and records
# /pcl_pose and /alignment_status into OUT_DIR/result. OUT_DIR is deleted first.
#
# Needs a sourced workspace with mivia_rover_localization_bringup and
# lidar_localization_ros2 (built in Release). Runs on its own ROS domain, localhost
# only (REPLAY_DOMAIN_ID, default 96), so it never talks to a live rover. On a PC set
# the parameter files' cloud QoS to reliable (it already is in the bringup config),
# or the default 208 KB UDP buffer drops scans.
set -euo pipefail

if [ $# -lt 4 ]; then
  sed -n '2,17p' "$0" | sed 's/^# \{0,1\}//'
  exit 1
fi
BAG=$(realpath "$1")
MAP=$(realpath "$2")
OUT="$3"
read -r IX IY IZ IQZ IQW <<< "$4"
RATE="${5:-1.0}"
HERE=$(cd "$(dirname "$0")" && pwd)

for pkg in mivia_rover_localization_bringup lidar_localization_ros2; do
  ros2 pkg prefix "$pkg" > /dev/null 2>&1 || { echo "package $pkg not found: source the workspace" >&2; exit 1; }
done
[ -f "$MAP" ] || { echo "map not found: $MAP" >&2; exit 1; }

export ROS_DOMAIN_ID="${REPLAY_DOMAIN_ID:-96}" ROS_LOCALHOST_ONLY=1
rm -rf "$OUT"
mkdir -p "$OUT"

# Job control: each background job gets its own process group, with SIGINT not
# ignored (a non-interactive shell ignores it in background jobs), so stopping a job
# stops `ros2 launch` together with the nodes it started.
set -m
PIDS=()
cleanup() {
  for p in "${PIDS[@]}"; do kill -INT -- "-$p" 2>/dev/null || true; done
  sleep 5
  for p in "${PIDS[@]}"; do kill -TERM -- "-$p" 2>/dev/null || true; done
  sleep 2
  for p in "${PIDS[@]}"; do kill -KILL -- "-$p" 2>/dev/null || true; done
  wait 2>/dev/null || true
  ros2 daemon stop > /dev/null 2>&1 || true  # the one started on the replay domain
}
trap cleanup EXIT

echo "[replay] localization on domain $ROS_DOMAIN_ID, map $MAP"
ros2 launch mivia_rover_localization_bringup lidar_localization.launch.py \
  use_sim_time:=true map_path:="$MAP" > "$OUT/launch.log" 2>&1 &
PIDS+=($!)

# Wait until the lifecycle node is active (the map is loaded during configure).
for _ in $(seq 1 60); do
  ros2 lifecycle get /lidar_localization 2>/dev/null | grep -q '^active' && break
  sleep 1
done
ros2 lifecycle get /lidar_localization 2>/dev/null | grep -q '^active' \
  || { echo "lidar_localization did not become active, see $OUT/launch.log" >&2; exit 1; }

echo "[replay] initial pose x $IX y $IY z $IZ qz $IQZ qw $IQW"
ros2 topic pub --once -w 1 /lidar_localization/initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: lidar_map}, pose: {pose: {position: {x: $IX, y: $IY, z: $IZ}, orientation: {z: $IQZ, w: $IQW}}}}" \
  > "$OUT/initialpose.log" 2>&1

ros2 bag record -o "$OUT/result" /pcl_pose /alignment_status > "$OUT/record.log" 2>&1 &
REC=$!
PIDS+=($REC)
sleep 3

echo "[replay] playing $BAG at rate $RATE (this takes about as long as the bag / rate)"
ros2 bag play "$BAG" --clock --rate "$RATE" \
  --topics /velodyne_points /tf /tf_static \
  --qos-profile-overrides-path "$HERE/tf_static_qos.yaml" > "$OUT/play.log" 2>&1
sleep 3

# Stop the recorder first so it writes metadata.yaml, then the rest (trap).
kill -INT -- "-$REC"
wait "$REC" 2>/dev/null || true
echo "[replay] done: $OUT/result"
