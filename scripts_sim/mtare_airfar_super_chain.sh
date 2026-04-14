#!/bin/bash
# 脚本：M-TARE -> Air-FAR -> SUPER -> Sunray Control 链路（单机单机体）
# 说明：
# - M-TARE(tare_planner) 输出 /mtare/way_point (PointStamped)，作为 Air-FAR 的 /goal 输入。
# - Air-FAR 输出 /way_point，经 waypoint2goal 转成 SUPER 的 /goal_1。

set -e

WS_SETUP="/home/aswz/uav/super_control/devel/setup.bash"
THIRD_SETUP="$HOME/uav/third/catkin_ws/devel/setup.bash"

if [ ! -f "$WS_SETUP" ]; then
  echo "[ERROR] workspace setup not found: $WS_SETUP"
  exit 1
fi

GNOME_TERM=$(command -v gnome-terminal || true)
if [ -z "$GNOME_TERM" ]; then
  echo "[ERROR] gnome-terminal not found. Please run the roslaunch commands manually."
  exit 1
fi

# Choose scenario for M-TARE: tunnel / garage / campus / indoor / forest / matterport
MTARE_SCENARIO=${1:-tunnel}

# Optional parameter profile overrides (keep empty to use launch defaults)
# Example:
#   AIRFAR_CONFIG_FILE=unknown_explore \
#   SUPER_CONFIG=sunray_unknown_explore_ros1_uav1.yaml \
#   USE_CLAMP_SUPER_GOAL_Z=true CLAMP_SUPER_GOAL_Z_MIN=8.0 CLAMP_SUPER_GOAL_Z_MAX=12.0 \
#   ./scripts_sim/mtare_airfar_super_chain.sh tunnel
AIRFAR_CONFIG_FILE=${AIRFAR_CONFIG_FILE:-}
SUPER_CONFIG=${SUPER_CONFIG:-}
USE_FIXED_SUPER_GOAL_Z=${USE_FIXED_SUPER_GOAL_Z:-}
FIXED_SUPER_GOAL_Z=${FIXED_SUPER_GOAL_Z:-}
USE_CLAMP_SUPER_GOAL_Z=${USE_CLAMP_SUPER_GOAL_Z:-}
CLAMP_SUPER_GOAL_Z_MIN=${CLAMP_SUPER_GOAL_Z_MIN:-}
CLAMP_SUPER_GOAL_Z_MAX=${CLAMP_SUPER_GOAL_Z_MAX:-}

AIRFAR_ARGS=""
if [ -n "$AIRFAR_CONFIG_FILE" ]; then
  AIRFAR_ARGS="$AIRFAR_ARGS airfar_config_file:=$AIRFAR_CONFIG_FILE"
fi
if [ -n "$SUPER_CONFIG" ]; then
  AIRFAR_ARGS="$AIRFAR_ARGS super_config:=$SUPER_CONFIG"
fi
if [ -n "$USE_FIXED_SUPER_GOAL_Z" ]; then
  AIRFAR_ARGS="$AIRFAR_ARGS use_fixed_super_goal_z:=$USE_FIXED_SUPER_GOAL_Z"
fi
if [ -n "$FIXED_SUPER_GOAL_Z" ]; then
  AIRFAR_ARGS="$AIRFAR_ARGS fixed_super_goal_z:=$FIXED_SUPER_GOAL_Z"
fi
if [ -n "$USE_CLAMP_SUPER_GOAL_Z" ]; then
  AIRFAR_ARGS="$AIRFAR_ARGS use_clamp_super_goal_z:=$USE_CLAMP_SUPER_GOAL_Z"
fi
if [ -n "$CLAMP_SUPER_GOAL_Z_MIN" ]; then
  AIRFAR_ARGS="$AIRFAR_ARGS clamp_super_goal_z_min:=$CLAMP_SUPER_GOAL_Z_MIN"
fi
if [ -n "$CLAMP_SUPER_GOAL_Z_MAX" ]; then
  AIRFAR_ARGS="$AIRFAR_ARGS clamp_super_goal_z_max:=$CLAMP_SUPER_GOAL_Z_MAX"
fi

$GNOME_TERM --window \
  --tab -- bash -lc "source $WS_SETUP; if rostopic list >/dev/null 2>&1; then echo '[INFO] ROS master already running; skip roscore'; else roscore; fi; exec bash" \
  --tab -- bash -lc "sleep 1.0; source $WS_SETUP; rosparam set /use_sim_time true; echo '/use_sim_time set to true'; exec bash" \
  --tab -- bash -lc "sleep 2.0; source $WS_SETUP; roslaunch sunray_simulator sim_outdoor.launch rviz_enable:=false; exec bash" \
  --tab -- bash -lc "sleep 2.5; source $WS_SETUP; roslaunch sunray_uav_control external_fusion.launch external_source:=2; exec bash" \
  --tab -- bash -lc "sleep 3.0; source $WS_SETUP; roslaunch sunray_planner_utils livox_time_sync.launch uav_ns:=uav1; exec bash" \
  --tab -- bash -lc "sleep 4.0; source $WS_SETUP; roslaunch sunray_simulator launch_chain/mtare_airfar_super.launch uav_ns:=uav1 drone_id:=1 mtare_scenario:=$MTARE_SCENARIO $AIRFAR_ARGS; exec bash" \
  --tab -- bash -lc "sleep 4.5; source $WS_SETUP; roslaunch sunray_uav_control sunray_control_node.launch; exec bash" \
  --tab -- bash -lc "sleep 5.0; source $WS_SETUP; roslaunch sunray_uav_control terminal_control.launch uav_id:=1; exec bash"

# terrain_analysis 在home catkin_ws 里
if [ -f "$THIRD_SETUP" ]; then
  # NOTE: In some third-party workspaces, `terrain_analysis_ext.launch` may already
  # start the same node name as `terrain_analysis.launch` (e.g. `terrainAnalysis`).
  # Launching both can cause a name collision and shutdown.
  START_TERRAIN_BASE=${START_TERRAIN_BASE:-0}
  $GNOME_TERM --window \
    --tab -- bash -lc "sleep 2.0; source $THIRD_SETUP; roslaunch terrain_analysis_ext terrain_analysis_ext.launch __ns:=/uav1; exec bash"

  if [[ "$START_TERRAIN_BASE" == "1" ]]; then
    $GNOME_TERM --window \
      --tab -- bash -lc "sleep 2.0; source $THIRD_SETUP; roslaunch terrain_analysis terrain_analysis.launch __ns:=/uav1; exec bash"
  fi
else
  echo "[WARN] third workspace setup not found: $THIRD_SETUP"
  echo "       Skip terrain_analysis launches. If M-TARE/Air-FAR needs /uav1/terrain_map(_ext), start them manually."
fi
