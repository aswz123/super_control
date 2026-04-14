#!/usr/bin/env bash
set -euo pipefail

# Record exploration data for 3 UAVs into a rosbag, then export results (trajectory + last map clouds) on stop.
# Usage:
#   ./scripts_sim/record_explore_results_3uav.sh [run_name]
# Env overrides:
#   UAVS="uav1,uav2,uav3"   ODOM_SUFFIX="/sunray/gazebo_pose"   GOAL_SUFFIX="/goal_1"   TRAJ_SUFFIX="/sunray/uav_trajectory"   REF_TRAJ_SUFFIX="/sunray/reference_trajectory"   POLY_TRAJ_SUFFIX="/poly_traj"   CMD_SUFFIX="/pos_cmd"   EXPORT_ROGMAP=1
#   RECORD_PROFILE="lite|full"   RECORD_HEAVY_TOPICS=0|1   BAG_COMPRESS="lz4|bz2|none"   BAG_SPLIT_SIZE_MB=0

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
UAVS="${UAVS:-uav1,uav2,uav3}"
ODOM_SUFFIX="${ODOM_SUFFIX:-/sunray/gazebo_pose}"
GOAL_SUFFIX="${GOAL_SUFFIX:-/goal_1}"
TRAJ_SUFFIX="${TRAJ_SUFFIX:-/sunray/uav_trajectory}"
REF_TRAJ_SUFFIX="${REF_TRAJ_SUFFIX:-/sunray/reference_trajectory}"
POLY_TRAJ_SUFFIX="${POLY_TRAJ_SUFFIX:-/poly_traj}"
CMD_SUFFIX="${CMD_SUFFIX:-/pos_cmd}"
EXPORT_ROGMAP="${EXPORT_ROGMAP:-1}"
RECORD_PROFILE="${RECORD_PROFILE:-full}"
RECORD_HEAVY_TOPICS="${RECORD_HEAVY_TOPICS:-1}"
BAG_COMPRESS="${BAG_COMPRESS:-lz4}"
# 0 means no split (single bag file). Set >0 to enable split by size (MB).
BAG_SPLIT_SIZE_MB="${BAG_SPLIT_SIZE_MB:-0}"

RUN_NAME="${1:-explore_$(date +%Y%m%d_%H%M%S)}"
OUT_DIR="$ROOT_DIR/records/${RUN_NAME}"
BAG_DIR="$OUT_DIR/bag"
EXPORT_DIR="$OUT_DIR/export"

mkdir -p "$BAG_DIR" "$EXPORT_DIR"

echo "[record] run: $RUN_NAME"
echo "[record] out: $OUT_DIR"
echo "[record] uavs: $UAVS"
echo "[record] profile: $RECORD_PROFILE, heavy_topics: $RECORD_HEAVY_TOPICS"
echo "[record] compress: $BAG_COMPRESS, split_size_mb: $BAG_SPLIT_SIZE_MB"

# Build topic list
IFS=',' read -r -a UAV_ARR <<< "$UAVS"
TOPICS=("/tf" "/tf_static" "/clock")

for u in "${UAV_ARR[@]}"; do
  u="${u//[[:space:]]/}"
  [[ -z "$u" ]] && continue

  SUPER_NS="/${u}/${u}_super_planner"

  TOPICS+=("/${u}${ODOM_SUFFIX}")
  TOPICS+=("/${u}${GOAL_SUFFIX}")
  TOPICS+=("/${u}${TRAJ_SUFFIX}" "/${u}${REF_TRAJ_SUFFIX}" "/${u}${POLY_TRAJ_SUFFIX}" "/${u}${CMD_SUFFIX}")
  TOPICS+=("${SUPER_NS}/fsm/path")

  if [[ "$RECORD_PROFILE" == "full" || "$RECORD_HEAVY_TOPICS" == "1" ]]; then
    # Large map/pointcloud-like topics can dominate bag size.
    TOPICS+=("/${u}/global_points")
    TOPICS+=("${SUPER_NS}/rog_map/unk" "${SUPER_NS}/rog_map/occ" "${SUPER_NS}/rog_map/inf_unk" "${SUPER_NS}/rog_map/inf_occ")
  fi

done

# Start recording in background
BAG_PREFIX="$BAG_DIR/${RUN_NAME}"

ROSBAG_ARGS=(record -O "$BAG_PREFIX")
if [[ "$BAG_COMPRESS" == "lz4" ]]; then
  ROSBAG_ARGS+=(--lz4)
elif [[ "$BAG_COMPRESS" == "bz2" ]]; then
  ROSBAG_ARGS+=(--bz2)
fi
if [[ "$BAG_SPLIT_SIZE_MB" =~ ^[0-9]+$ ]] && [[ "$BAG_SPLIT_SIZE_MB" -gt 0 ]]; then
  ROSBAG_ARGS+=(--split --size="$BAG_SPLIT_SIZE_MB")
fi
ROSBAG_ARGS+=("${TOPICS[@]}")
ROSBAG_ARGS+=("__name:=record_${RUN_NAME}")

set +e
rosbag "${ROSBAG_ARGS[@]}" &
REC_PID=$!
set -e

echo "[record] rosbag PID: $REC_PID"
echo "[record] Press ENTER to stop and export..."
read -r _

echo "[record] Stopping rosbag..."
kill -INT "$REC_PID" 2>/dev/null || true
wait "$REC_PID" 2>/dev/null || true

# Find resulting bag file
BAG_FILE=""
if ls "$BAG_DIR"/*.bag >/dev/null 2>&1; then
  # take the newest
  BAG_FILE="$(ls -t "$BAG_DIR"/*.bag | head -n 1)"
fi

if [[ -z "$BAG_FILE" ]]; then
  echo "[record] ERROR: no .bag file found in $BAG_DIR"
  exit 1
fi

echo "[export] bag: $BAG_FILE"

# Source ROS env if user hasn't
if [[ -f "$ROOT_DIR/devel/setup.bash" ]]; then
  # shellcheck disable=SC1090
  source "$ROOT_DIR/devel/setup.bash"
fi

ANALYZER="$ROOT_DIR/scripts_sim/analyze_explore_bag_3uav.py"
if [[ ! -f "$ANALYZER" ]]; then
  echo "[export] ERROR: analyzer not found: $ANALYZER"
  exit 1
fi

ARGS=(--bag "$BAG_FILE" --out "$EXPORT_DIR" --uavs "$UAVS" --odom-suffix "$ODOM_SUFFIX")
if [[ "$EXPORT_ROGMAP" == "1" ]]; then
  ARGS+=(--export-rogmap)
fi

python3 "$ANALYZER" "${ARGS[@]}"

echo "[done] Export dir: $EXPORT_DIR"
echo "[done] Summary: $EXPORT_DIR/summary.txt"
