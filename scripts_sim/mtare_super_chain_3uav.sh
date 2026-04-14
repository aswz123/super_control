#!/bin/bash
# 3-UAV collaborative chain bringup (simulation) - NO Air-FAR
# - Gazebo 3 UAV sim
# - Livox time sync for uav1/uav2/uav3
# - M-TARE(TARE) -> waypoint2goal -> SUPER chain for all 3 UAVs

set -e

# Pick a vehicle model that actually has a 3D LiDAR.
# Override via env var, e.g. `VEHICLE=sunray300_with_mid360 ./scripts_sim/mtare_super_chain_3uav_no_airfar.sh`
VEHICLE=${VEHICLE:-sunray150_with_mid360}
echo "Using vehicle model: ${VEHICLE}"

WS_SETUP="/home/aswz/uav/super_control/devel/setup.bash"
THIRD_SETUP="$HOME/uav/third/catkin_ws/devel/setup.bash"

MTARE_SCENARIO=${MTARE_SCENARIO:-tunnel}
SUPER_CONFIG_UAV1=${SUPER_CONFIG_UAV1:-sunray_sim_ros1_uav1.yaml}
SUPER_CONFIG_UAV2=${SUPER_CONFIG_UAV2:-sunray_sim_ros1_uav2.yaml}
SUPER_CONFIG_UAV3=${SUPER_CONFIG_UAV3:-sunray_sim_ros1_uav3.yaml}

START_TERRAIN_EXT=${START_TERRAIN_EXT:-0}

has_master() {
  command -v rostopic >/dev/null 2>&1 && rostopic list >/dev/null 2>&1
}

if has_master; then
  echo "ROS master already running; skip roscore"
  START_ROSCORE=0
else
  START_ROSCORE=1
fi

if [[ ${START_ROSCORE} -eq 1 ]]; then
  gnome-terminal --window -e 'bash -c "roscore; exec bash"'
  sleep 1.0
fi
gnome-terminal --window \
  --tab -e 'bash -c "rosparam set /use_sim_time true; echo /use_sim_time=true; exec bash"' \
  --tab -e 'bash -c "sleep 1.0; roslaunch sunray_simulator sunray_sim_3uav_cave.launch vehicle:='"$VEHICLE"'; exec bash"' \
  --tab -e 'bash -c "sleep 2.0; roslaunch sunray_uav_control external_fusion_swarm.launch uav_num:=3 external_source:=2; exec bash"' \
  --tab -e 'bash -c "sleep 3.0; roslaunch sunray_uav_control sunray_control_node_swarm.launch uav_num:=3; exec bash"' \
  --tab -e 'bash -c "sleep 4.0; roslaunch sunray_uav_control terminal_control.launch uav_num:=3; exec bash"' \
  --tab -e 'bash -c "sleep 2.0; roslaunch sunray_planner_utils livox_time_sync.launch uav_ns:=uav1; exec bash"' \
  --tab -e 'bash -c "sleep 2.0; roslaunch sunray_planner_utils livox_time_sync.launch uav_ns:=uav2; exec bash"' \
  --tab -e 'bash -c "sleep 2.0; roslaunch sunray_planner_utils livox_time_sync.launch uav_ns:=uav3; exec bash"' \
  --tab -e 'bash -c "sleep 3.0; source /home/aswz/uav/super_control/devel/setup.bash; roslaunch sunray_simulator mtare_super.launch mtare_scenario:='"$MTARE_SCENARIO""' super_config_uav1:='"$SUPER_CONFIG_UAV1""' super_config_uav2:='"$SUPER_CONFIG_UAV2""' super_config_uav3:='"$SUPER_CONFIG_UAV3""' use_fixed_super_goal_z:=false use_clamp_super_goal_z:=false; exec bash"'


# # Optional: terrain_analysis_ext (in third-party workspace) publishes /uavX/terrain_map(_ext)
# if [[ "$START_TERRAIN_EXT" == "1" && -f "$THIRD_SETUP" ]]; then
#   gnome-terminal --window \
#     --tab -- bash -lc "sleep 2.0; source $THIRD_SETUP; roslaunch terrain_analysis_ext terrain_analysis_ext.launch __ns:=/uav1; exec bash" \
#     --tab -- bash -lc "sleep 2.0; source $THIRD_SETUP; roslaunch terrain_analysis_ext terrain_analysis_ext.launch __ns:=/uav2; exec bash" \
#     --tab -- bash -lc "sleep 2.0; source $THIRD_SETUP; roslaunch terrain_analysis_ext terrain_analysis_ext.launch __ns:=/uav3; exec bash"
# elif [[ "$START_TERRAIN_EXT" == "1" ]]; then
#   echo "[WARN] START_TERRAIN_EXT=1 but third workspace setup not found: $THIRD_SETUP"
# fi

# Keep your existing third-party terrain window behavior consistent with the original script.
gnome-terminal --window \
 --tab -e 'bash -c "cd /home/aswz/uav/third/catkin_ws && source devel/setup.bash && ./terrain.sh; exec bash"' \
