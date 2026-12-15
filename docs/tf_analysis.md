# 任务二：TF 依赖分析与非核心变换停发说明

导出文件：

- 修改前：`results/task1/tf_before.txt`（导航 TF 24 条变换，同时有 `.dot` / `.json`）；
  仿真源头 `results/task1/sim_tf_before.txt`（`sim_tf`/`sim_tf_static`，21 条 RSP 边）
- 修改后：`results/task2/tf_after.txt`（导航 TF 8 条变换）；
  仿真源头 `results/task2/sim_tf_after.txt`（`sim_tf` 只剩 5 条核心 RSP 边）

导出工具：`scripts/tf_export.py`，订阅 `/red_standard_robot1/tf` 与
`/red_standard_robot1/tf_static`（源头证据则订阅 `sim_tf`/`sim_tf_static`），
保存每条边的最新平移/旋转并生成树。

## 1. 导航实际查询的坐标系

| 模块 | 配置项 / 代码 | 使用的坐标系 |
| --- | --- | --- |
| 定位输出 point_lio / loam_interface | `loam_interface`: `odom_frame=odom`, `base_frame=base_footprint`, `lidar_frame=front_mid360`，订阅 `aft_mapped_to_init` 与 `cloud_registered` | `odom`, `base_footprint`, `front_mid360` |
| 重定位 small_gicp | `small_gicp_relocalization`: `map_frame=map`, `odom_frame=odom`, `base_frame=base_footprint`, `robot_base_frame=gimbal_yaw`, `lidar_frame=front_mid360`, `init_pose=[0,0,0,0,0,0]` | `map`, `odom`, `base_footprint`, `gimbal_yaw`, `front_mid360` |
| 雷达坐标转换 sensor_scan_generation | `lidar_frame=front_mid360`, `base_frame=base_footprint`, `robot_base_frame=gimbal_yaw` | `front_mid360`, `base_footprint`, `gimbal_yaw` |
| 局部代价地图 local_costmap | `global_frame=odom`, `robot_base_frame=gimbal_yaw_fake`，观测 `sensor_frame=front_mid360` | `odom`, `gimbal_yaw_fake`, `front_mid360` |
| 全局代价地图 global_costmap | `global_frame=map`, `robot_base_frame=gimbal_yaw_fake`，观测 `sensor_frame=front_mid360` | `map`, `gimbal_yaw_fake`, `front_mid360` |
| 全局规划器 planner_server (Theta*) | 订阅全局代价地图，规划 `map` 系下的起终点 | `map`, `gimbal_yaw_fake` |
| 局部控制器 controller_server | `odom_topic=odometry`, `FollowPath` 使用 `odom` 局部代价地图，`robot_base_frame=gimbal_yaw_fake`，`transform_tolerance=0.1` | `odom`, `gimbal_yaw_fake` |
| 行为服务器 behavior_server | `local_frame=odom`, `global_frame=map`, `robot_base_frame=gimbal_yaw_fake` | `odom`, `map`, `gimbal_yaw_fake` |
| BT 导航器 / 路点跟随 bt_navigator、waypoint_follower | `global_frame=map`, `robot_base_frame=gimbal_yaw_fake`, `odom_topic=odometry` | `map`, `gimbal_yaw_fake` |
| 速度变换 fake_vel_transform | `robot_base_frame=gimbal_yaw`, `fake_robot_base_frame=gimbal_yaw_fake`, 订阅 `odometry` 的 yaw | `gimbal_yaw`, `gimbal_yaw_fake` |

> 说明：`gimbal_yaw_odom` 与 `gimbal_pitch_odom` 虽然名字里带 `odom`，但它们是
> `robot_state_publisher` 发布的 **机器人内部关节链中间坐标系**
> （`chassis -> gimbal_yaw_odom -> gimbal_pitch_odom -> gimbal_yaw`），
> 导航节点代码并不直接按名字查询它们；它们是 `chassis` 到 `gimbal_yaw` 以及
> `gimbal_yaw_fake` 的唯一 TF 通路，因此属于**结构性核心帧**，不能停发。

## 2. 保持发布的 8 条变换（核心 / 链必经）

| 序号 | 变换 | 依据 |
| --- | --- | --- |
| 1 | `map -> odom` | small_gicp 重定位输出，全局代价地图、规划器和 BT 在 `map` 系工作必需 |
| 2 | `odom -> base_footprint` | point_lio/loam_interface 里程计输出，局部代价地图、控制器和控制/定位衔接必需 |
| 3 | `base_footprint -> chassis` | 机器人本体静态链，连接底盘与传感器、云台 |
| 4 | `chassis -> front_mid360` | MID360 雷达外参，点云转换到 `base_footprint`/`odom`/`map` 必需 |
| 5 | `chassis -> gimbal_yaw_odom` | 云台 yaw 关节动态链的第一段，通往 `gimbal_yaw` 的必经边 |
| 6 | `gimbal_yaw_odom -> gimbal_pitch_odom` | 云台内部固定链，通往 `gimbal_yaw` 的必经边 |
| 7 | `gimbal_pitch_odom -> gimbal_yaw` | `loam_interface` / `sensor_scan_generation` / `small_gicp` / `fake_vel_transform` 的 `robot_base_frame=gimbal_yaw` |
| 8 | `gimbal_yaw -> gimbal_yaw_fake` | `fake_vel_transform` 发布的导航基座系；代价地图、控制器、BT、行为服务器、路点跟随均以 `gimbal_yaw_fake` 为 `robot_base_frame` |

## 3. 停发的 16 条非核心变换及逐条依据

停发方式（源头停发）：`spawn_robots.launch.py` 中 Gazebo spawn 使用原始 SDF
字符串，`robot_state_publisher` 使用由 SDF 派生的 URDF。任务二以
`TF_SOURCE_PRUNE=1` 启动仿真容器时，`setup/patch_sim.py` 注入的
`prune_robot_description()` 会把下表 16 个子帧对应的 link/joint 从 RSP 专用
URDF 中删除，RSP 从源头就不再发布这 16 条变换（`sim_tf` 由 21 条降为 5 条，
见 `results/task2/sim_tf_after.txt`）；Gazebo 物理、传感器与控制器仍看到完整
机器人。`scripts/tf_gate.py` 在任务二只做 `sim_tf -> tf` 话题转发（空 block
列表），其过滤功能保留为对照/兜底路径。导航 TF 8 条 = RSP 核心 5 条 +
`map->odom` + `odom->base_footprint` + `gimbal_yaw->gimbal_yaw_fake`。

| 序号 | 停发的变换（父 -> 子） | 依据 |
| --- | --- | --- |
| 1 | `chassis -> armor_support_frame_0` | 装甲板安装支架，仅用于装甲灯条可视化/射击判定，导航无任何节点查询 |
| 2 | `armor_support_frame_0 -> armor_0` | 装甲板 0 本体，同上 |
| 3 | `chassis -> armor_support_frame_1` | 装甲板 1 支架，导航不查询 |
| 4 | `armor_support_frame_1 -> armor_1` | 装甲板 1 本体，导航不查询 |
| 5 | `chassis -> armor_support_frame_2` | 装甲板 2 支架，导航不查询 |
| 6 | `armor_support_frame_2 -> armor_2` | 装甲板 2 本体，导航不查询 |
| 7 | `chassis -> armor_support_frame_3` | 装甲板 3 支架，导航不查询 |
| 8 | `armor_support_frame_3 -> armor_3` | 装甲板 3 本体，导航不查询 |
| 9 | `chassis -> front_left_wheel` | 左前轮关节，仅用于轮子可视化；底盘里程计由 Gazebo/point_lio 提供，不依赖轮式关节 TF |
| 10 | `chassis -> front_right_wheel` | 右前轮关节，同上 |
| 11 | `chassis -> rear_left_wheel` | 左后轮关节，同上 |
| 12 | `chassis -> rear_right_wheel` | 右后轮关节，同上 |
| 13 | `chassis -> front_rplidar_a2` | 2D 雷达外参；本导航栈使用 MID360 + point_lio，`rplidar_a2` 话题未被订阅，`pointcloud_to_laserscan` 仅在 SLAM 模式下用 `base_footprint`，`front_rplidar_a2` 不在任何查询链上 |
| 14 | `chassis -> light_indicator` | 灯效指示模块，仅可视化 |
| 15 | `gimbal_yaw -> gimbal_pitch` | 云台俯仰关节；导航只使用 `gimbal_yaw` / `gimbal_yaw_fake`，相机传感器已在本仿真配置中关闭，无相机/云台俯仰消费方 |
| 16 | `gimbal_pitch -> speed_monitor` | 速度监测灯条，仅可视化，且其父帧 `gimbal_pitch` 已停发 |

修改后的导航 TF 树恰好只包含第 2 节的 8 条变换，仿真源头 `sim_tf` 只剩
5 条核心 RSP 边，与上表 16 条停发项一致：`24 - 16 = 8`、`21 - 16 = 5`，
无遗漏、无误停。使用同一目标点复跑任务一，结果见 `results/task2/run.json`
（具体数字以 README 第 5.2 节的最新统一复跑记录为准）。

## 4. 未出现在本树中的上游非核心帧

为满足 WSL2 软件渲染的实时性，仿真容器关闭了未参与导航的
`industrial_camera` 传感器（`setup/patch_sim.py`）。因此上游完整机器人描述中的
`front_industrial_camera` / `front_industrial_camera_optical_frame` 两条 TF
在本项目 TF 树中本来就不存在；若保留相机，它们同样属于与导航无关的可停发变换。
