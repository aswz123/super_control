#!/usr/bin/env bash
set -euo pipefail

# Build M-TARE packages (tare_msgs + tare_planner) into isolated build folders.
# Usage:
#   ./build_mtare.sh [-jN] [--cmake-args ...]

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

if ! command -v catkin_make >/dev/null 2>&1; then
  echo "catkin_make not found in PATH. Did you source your ROS setup.bash?" >&2
  exit 127
fi

build_pkg() {
  local src_path="$1"
  local build_suffix="$2"
  shift 2
  echo
  echo "=== Building ${src_path} ==="
  catkin_make --source "${src_path}" --build "build/mtare_planner/${build_suffix}" "$@"
}

# Messages first
build_pkg "External_Module/mtare_planner/src/tare_msgs" "tare_msgs" "$@"
# Planner
build_pkg "External_Module/mtare_planner/src/tare_planner" "tare_planner" "$@"

echo
echo "[build_mtare] Done"
