# SUPER Planner 集成变更说明

## 背景
为了在 Sunray 仿真环境中运行 SUPER super_planner，我们对消息格式、桥接节点与启动流程进行了多项调整，确保 SUPER 输出的 `quadrotor_msgs/PositionCommand` 能被 Sunray 控制栈无缝消费，并解决编译与运行期的兼容问题。

## 关键改动
### 1. 统一 PositionCommand 消息结构
为匹配 SUPER 期望的字段集，我们扩展了所有引用 `PositionCommand.msg` 的实现：
- `Simulation/simulator_utils/Utils/quadrotor_msgs/msg/PositionCommand.msg`
- `General_Module/sunray_common/sunray_msgs/msg/PositionCommand.msg`
- `External_Module/FUEL/uav_simulator/Utils/quadrotor_msgs/msg/PositionCommand.msg`
- `External_Module/FUEL/uav_simulator/Utils/multi_map_server/quadrotor_msgs/msg/PositionCommand.msg`
- `External_Module/ego-planner-swarm/src/uav_simulator/Utils/quadrotor_msgs/msg/PositionCommand.msg`

新增字段包括 `jerk`、`angular_velocity`、`attitude`、`thrust`、`vel_norm`、`acc_norm`，并补充 `TRAJECTORY_STATUS_EMER` 与 `ACTION_STOP` 常量。完成后重新运行消息包构建：

```bash
catkin_make --source Simulation/simulator_utils/Utils/quadrotor_msgs --build build/mars_quadrotor_msgs
catkin_make --source General_Module/sunray_common --build build/sunray_common
```

### 2. 新增 PositionCommand 桥接节点
- 新文件：`General_Module/sunray_planner_utils/src/quad_poscmd_bridge.cpp`
- 功能：订阅 `quadrotor_msgs/PositionCommand`，逐字段复制并发布为 `sunray_msgs/PositionCommand`，解决 `positionCmd2sunray` 订阅时的 MD5 不匹配。
- 依赖与可执行体注册：
  - `General_Module/sunray_planner_utils/CMakeLists.txt`
  - `General_Module/sunray_planner_utils/package.xml`
- 构建命令：

```bash
catkin_make --source General_Module/sunray_planner_utils --build build/sunray_planner_utils
```

### 3. 启动流程调整
`Simulation/sunray_simulator/launch_super/test.launch` 新增：
- `cmd_topic_sunray` 参数（缺省 `/uav1/pos_cmd_sunray`）。
- `quad_poscmd_bridge` 节点，负责 `/uav1/pos_cmd` → `/uav1/pos_cmd_sunray`。
- `positionCmd2sunray` 订阅桥接后的话题，避免直接消费 `quadrotor_msgs`。

## 验证情况
- `catkin_make --source External_Module/SUPER/super_planner --build build/super_planner`：`fsm_node` 成功编译并链接。
- SUPER 运行日志已不再出现 `/uav1/pos_cmd` MD5 mismatch，轨迹能够生成并发布到 Sunray 控制链路。
- 仍存在的 WARN（如优化失败、Ogre 资源提示）源自原项目，未在本次修改内处理。

## 使用建议
1. 启动示例：

   ```bash
   roslaunch sunray_simulator launch_super/test.launch
   ```

2. 检查桥接节点输出：
   - 话题 `/uav1/pos_cmd`：SUPER 原始命令。
   - 话题 `/uav1/pos_cmd_sunray`：桥接后的 Sunray 消息，可通过 `rostopic echo` 验证。

3. 若需多机扩展，可在 launch 中为每架 UAV 添加独立的 `quad_poscmd_bridge`，调整 `input_topic` / `output_topic` 参数即可。

## 后续工作
- 根据需要扩展 `quad_poscmd_bridge` 的动态配置能力或将其改写为 nodelet，以降低话题复制开销。
- 继续观察 `super_planner` 优化失败日志，必要时调参或提供更细粒度的诊断记录。

## Air-FAR 集成与资源配置
- 在 `Simulation/sunray_simulator/launch_far/air_far.launch` 中新增 `uav_ns`、话题重映射以及 `sunray_planner_utils/waypoint2goal` 桥接节点，实现 Air-FAR `/way_point` → SUPER `/goal_1` 的自动转换，可通过 `waypoint_topic` / `super_goal_topic` 等参数重定向。
- 为避免 OOM，`External_Module/Air-FAR/src/airfar_planner/config/default.yaml` 调低了仿真负载：`main_run_freq=5.0`、`voxel_dim=0.25`、`sensor_range=15.0`、`neighbor_layer_num=0`、`MapHandler/map_grid_max_length=200`、`Graph/terrain_inflate_size=2` 等。若仍触发 OOM，可进一步缩小 `sensor_range` 或增大 `voxel_dim`。
- 推荐启动顺序：先 `roscore` → 仿真环境/Gazebo → `roslaunch sunray_simulator launch_super/super.launch` → `roslaunch sunray_simulator launch_far/air_far.launch use_graph_decoder:=false`，确认运行稳定后再按需启用 Graph Decoder。
