#!/bin/bash
# 脚本：单个无人机super测试脚本（super地图输入来自三维激光雷达实时点云）

gnome-terminal --window -e 'bash -c "roscore; exec bash"' \
--tab -e 'bash -c "sleep 1.0; rosparam set /use_sim_time true; echo \"/use_sim_time set to true\"; exec bash"' \
--tab -e 'bash -c "sleep 2.0; roslaunch sunray_simulator sim_outdoor.launch rviz_enable:=false; exec bash"' \
--tab -e 'bash -c "sleep 2.0; roslaunch sunray_uav_control external_fusion.launch external_source:=2; exec bash"' \
--tab -e 'bash -c "sleep 2.0; roslaunch sunray_planner_utils livox_time_sync.launch uav_ns:=uav1; exec bash"' \
--tab -e 'bash -c "sleep 2.0; roslaunch sunray_uav_control sunray_control_node.launch; exec bash"' \
--tab -e 'bash -c "sleep 2.0; roslaunch sunray_uav_control terminal_control.launch uav_id:=1; exec bash"' \


gnome-terminal --window -e 'bash -c "sleep 2.0; source ~/uav/third/catkin_ws/devel/setup.bash; roslaunch terrain_analysis terrain_analysis.launch; exec bash"' \
--tab -e 'bash -c "sleep 2.0; source ~/uav/third/catkin_ws/devel/setup.bash; roslaunch terrain_analysis_ext terrain_analysis_ext.launch; exec bash"' \
