#!/usr/bin/env bash
set -euo pipefail

# Ensure we are executing from the workspace root so relative paths resolve correctly.
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}"

build_pkg() {
  local src_path="$1"
  local build_suffix="$2"
  echo "=== Building ${src_path} ==="
  catkin_make --source "${src_path}" --build "build/air_far/${build_suffix}"
}

build_pkg "External_Module/Air-FAR/src/nav_graph_msg" "nav_graph_msg"
build_pkg "External_Module/Air-FAR/src/route_goal_msg" "route_goal_msg"
build_pkg "External_Module/Air-FAR/src/visibility_graph_msg" "visibility_graph_msg"
build_pkg "External_Module/Air-FAR/src/graph_decoder" "graph_decoder"
build_pkg "External_Module/Air-FAR/src/teleop_rviz_plugin" "teleop_rviz_plugin"
build_pkg "External_Module/Air-FAR/src/waypoint_rviz_plugin" "waypoint_rviz_plugin"
build_pkg "External_Module/Air-FAR/src/airfar_planner" "airfar_planner"
