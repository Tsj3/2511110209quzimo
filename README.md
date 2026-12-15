# 项目实践（一）——SMBU 仿真导航

本项目选择任务书中的**仿真导航**方向，在 SMBU 原仿真地图与导航栈上完成：

1. **任务一**：单点导航（目标点、停止位姿、位置/朝向误差、耗时、动作结果）。
2. **任务二**：停发非核心 TF（修改前后 TF 树、逐条依据、同目标点复跑）。
3. **任务三**：补完/使用 SMBU 自带的路点导航（≥4 个路点、顺序到达、失败即停并记录）。

定位、全局规划、局部规划和底盘控制全部直接使用上游模块：`point_lio`、
`small_gicp_relocalization`、`terrain_analysis`、`terrain_analysis_ext`、
`nav2_theta_star_planner`、`pb_omni_pid_pursuit_controller`、
`velocity_smoother`、`fake_vel_transform`、`nav2_waypoint_follower`。本项目只做了
参数配置、仿真裁剪、TF 过滤和任务记录脚本，没有替换任何导航算法实现。

---

## 1. 环境版本

| 组件 | 版本 |
| --- | --- |
| 宿主机 | Windows 11 + WSL2（Ubuntu 24.04） |
| Docker | 29.1.3（在 WSL2 内运行） |
| 仿真容器 | `ghcr.io/smbu-polarbear-robotics-team/rmu_gazebo_simulator:1.0.0`，容器内 Ubuntu 22.04.5，ROS 2 Humble，Ignition Gazebo Fortress 6.17.0 |
| 导航容器 | `ghcr.io/smbu-polarbear-robotics-team/pb2025_sentry_nav:1.3.2`，容器内 Ubuntu 22.04.5，ROS 2 Humble（`ros-base 0.10.0`），Nav2 `1.1.20` |
| 仿真/规划/控制 | `point_lio`、`small_gicp_relocalization`、`terrain_analysis`、`pb_omni_pid_pursuit_controller`、`nav2_theta_star_planner` 均来自上述镜像 |
| 自写脚本 | Python 3.10（容器内），`rclpy`、`tf2_ros`、`nav2_msgs` |

> 说明：容器内的“软件渲染”是 WSL2 无独立 X11 GPU 上下文时的稳妥方案（Mesa llvmpipe）。
> 仿真 1.0.0 镜像原始配置会生成两个机器人，并带一个 1920×1080@30 Hz 的相机；
> 本项目的仿真准备脚本把与导航无关的第二个机器人、相机传感器和 1v1 裁判系统去掉，
> 并把 Gazebo GUI 三维视图缩到 420×320，使 WSL2 下达到接近实时的仿真速度。

### 相对上游的改动范围

| 位置 | 改动 | 原因 |
| --- | --- | --- |
| 仿真容器（`setup/patch_sim.py`） | `rmuc_2025` 只保留 `red_standard_robot1` | 上游 `pb2027` 配置也只启用红方机器人；减少一半渲染负载 |
| 仿真容器 | 删除机器人模型中的 `industrial_camera` 传感器 | 导航任务只用 MID360 雷达 + IMU，相机不参与任何话题 |
| 仿真容器 | `gui.config` 窗口/3D 视图缩为 420×320 | 降低 llvmpipe 软件渲染开销 |
| 仿真容器 | `robot_state_publisher` 的 TF 重映射为 `sim_tf` / `sim_tf_static` | 让 `scripts/tf_gate.py` 有机会在导航边界停发非核心 TF |
| 仿真容器 | 不启动 `referee_system` | 导航任务不使用裁判系统 |
| `config/nav2_params.yaml` | `fake_vel_transform.init_spin_speed: 3.14 -> 0.0` | 关闭哨兵自旋；否则 `gimbal_yaw_fake` 始终抵消底盘旋转，朝向误差没有物理意义 |
| `config/nav2_params.yaml` | `general_goal_checker.yaw_goal_tolerance: 6.28 -> 0.15` | 上游 6.28 rad 等于不约束朝向；任务要求朝向误差在容差内，这里收紧到 0.15 rad |
| `config/nav2_params.yaml` | `waypoint_follower.stop_on_failure: false -> true` | 任务书要求任一路点失败或超时就在失败位置停止 |
| `config/nav2_params.yaml` | 控制器速度/加速度上限下调（`v_linear_{min,max}: ±2.5 -> ±0.8 m/s`，`velocity_smoother` 相应下调，`approach_velocity_scaling_dist: 1.0 -> 1.5`） | 上游全速控制器在 0.15 m 容差下会因惯性冲过目标约 0.6 m；降速后停车误差稳定在 0.15 m 内 |
| 新增脚本 | `tf_gate.py`、`tf_export.py`、`nav_task.py`、`project.yaml`、`tf_block.txt`、`setup/*` | 停发 TF、导出 TF、记录任务结果与一键复现 |

定位、全局规划、局部规划和底盘控制的**算法代码**均未修改；`nav2_params.yaml`
其余参数（地图、代价地图插件、规划器插件、控制器插件、行为树、坐标系等）保持上游原值。
完整上游参数备份在 `config/nav2_params_upstream.yaml`。

---

## 2. 目录结构

```text
nav_project/
├── README.md
├── config/
│   ├── project.yaml                 # 三项任务共用的仿真配置摘要
│   ├── nav2_params.yaml             # 本项目的 Nav2/定位参数（上游 + 小幅参数修改）
│   ├── nav2_params_upstream.yaml    # 上游 1.3.2 原始参数备份
│   ├── tf_block.txt                 # 任务二停发的 16 个子帧
│   └── map/rmuc_2025.yaml           # 上游原地图配置
├── scripts/
│   ├── nav_task.py                  # 任务一/二单点、任务三路点运行与记录
│   ├── tf_export.py                 # TF 树导出（txt/json/dot，自动等待静态 TF）
│   ├── tf_gate.py                   # TF 过滤/转发节点
│   ├── verify_results.py            # 自动验收检查（46 项）
│   └── status_nav.sh / check_sim.sh / measure_rtf.sh  # 调试辅助
├── setup/
│   ├── prepare_sim_image.sh         # 从官方镜像生成打补丁的 smbu_sim_nav:local
│   ├── start_sim_container.sh       # 启动仿真容器
│   ├── start_nav_container.sh       # 启动导航容器（可带 TF_BLOCK）
│   ├── reset_sim.sh                 # 重置仿真到初始位姿
│   ├── run_task1.sh / run_task2.sh / run_task3.sh  # 三项任务的一键复现
│   ├── run_all.sh                   # 一键复现全部任务 + 自动验收
│   ├── start_sim.sh / start_nav.sh  # 容器内入口脚本
│   └── patch_sim.py                 # 仿真容器补丁
├── docs/
│   └── tf_analysis.md               # 帧依赖、模块用帧、16 条停发依据
└── results/
    ├── task1/{run.json,tf_before.*}
    ├── task2/{run.json,tf_after.*}
    ├── task3/run.json
    └── task3_timeout/run.json
```

---

## 3. 统一仿真配置（三项任务共用）

### 3.1 配置原文

**地图（`config/map/rmuc_2025.yaml`，上游 `pb2025_sentry_nav` 原文件）**

```yaml
image: rmuc_2025.pgm
mode: trinary
resolution: 0.05
origin: [-3.58, -9.44, 0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.25
```

**机器人初始位姿（`gz_world.yaml` 中 `rmuc_2025` 的 spawn 配置）**

```yaml
rmuc_2025:
  - name: "red_standard_robot1"
    color: "red"
    x_pose: "3.4"
    y_pose: "9.5"
    z_pose: "0.28"
    yaw: "0.0"
```

注意两个坐标语境：

- Gazebo world 中机器人 spawn 在 `(3.4, 9.5, 0.28, yaw=0)`；
- 导航栈中 `point_lio` 从零初始化里程计，`small_gicp` 的
  `init_pose: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]`，因此**导航 `map` 系下机器人初始位姿为
  `(0, 0, 0)`**。本项目的目标点、误差和 TF 记录全部在 `map` 系下，
  导航初始位姿取 `(0, 0, 0)`；`map` 覆盖范围 `x∈[-3.58, 25.57]`、`y∈[-9.44, 6.76]`，
  起点 `(0,0)` 位于地图左侧空旷区。

**坐标系（`config/nav2_params.yaml` 原文摘录）**

```yaml
loam_interface:
  ros__parameters:
    state_estimation_topic: "aft_mapped_to_init"
    registered_scan_topic: "cloud_registered"
    odom_frame: "odom"
    base_frame: "base_footprint"
    lidar_frame: "front_mid360"

sensor_scan_generation:
  ros__parameters:
    lidar_frame: "front_mid360"
    base_frame: "base_footprint"
    robot_base_frame: "gimbal_yaw"

small_gicp_relocalization:
  ros__parameters:
    map_frame: "map"
    odom_frame: "odom"
    base_frame: "base_footprint"
    robot_base_frame: "gimbal_yaw"
    lidar_frame: "front_mid360"
    init_pose: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

fake_vel_transform:
  ros__parameters:
    robot_base_frame: "gimbal_yaw"
    fake_robot_base_frame: "gimbal_yaw_fake"
    init_spin_speed: 0.0
```

**到达容差与超时（`config/nav2_params.yaml` 原文摘录）**

```yaml
controller_server:
  ros__parameters:
    goal_checker_plugins: ["general_goal_checker"]
    general_goal_checker:
      stateful: True
      plugin: "nav2_controller::SimpleGoalChecker"
      xy_goal_tolerance: 0.15
      yaw_goal_tolerance: 0.15

waypoint_follower:
  ros__parameters:
    use_sim_time: True
    loop_rate: 20
    stop_on_failure: true
    waypoint_task_executor_plugin: "wait_at_waypoint"
    wait_at_waypoint:
      plugin: "nav2_waypoint_follower::WaitAtWaypoint"
      enabled: True
      waypoint_pause_duration: 200
```

**本项目任务级配置（`config/project.yaml` 原文摘录）**

```yaml
navigation:
  goal_frame: map                          # 三项任务相同
  position_tolerance_m: 0.15
  heading_tolerance_rad: 0.15
  single_point_timeout_s: 60.0             # 单点超时（墙钟秒）
  waypoint_timeout_s: 60.0                 # 每个路点超时（墙钟秒）
  waypoint_pause_ms: 200
  stop_on_failure: true

task1:
  goal: {x: 1.5, y: 0.0, yaw: 0.0}

task3:
  waypoints:
    - {x: 0.5, y: 0.0, yaw: 0.0}
    - {x: 1.5, y: 0.2, yaw: 0.0}
    - {x: 1.2, y: 1.4, yaw: 0.0}
    - {x: 0.8, y: 0.8, yaw: 0.0}
```

### 3.2 参数口径

| 项目 | 值 |
| --- | --- |
| 地图 | `rmuc_2025.pgm`，分辨率 0.05 m/pixel，origin `[-3.58, -9.44, 0]` |
| 导航初始位姿 | `map` 系 `(0, 0, 0)`（Gazebo spawn 见上） |
| 目标点坐标系 | `map` |
| 记录机器人实际位姿的坐标系 | `base_footprint`（`map -> base_footprint`，XY 欧氏距离 + yaw 差） |
| 位置容差 | 0.15 m |
| 朝向容差 | 0.15 rad（约 8.6°） |
| 单点超时 | 60 s（墙钟） |
| 路点单点超时 | 60 s（墙钟/路点） |
| 路点暂停 | 200 ms（上游 `WaitAtWaypoint` 原值） |
| 失败策略 | `stop_on_failure: true`；超时则由任务脚本 `cancel_goal_async` 取消 |

---

## 4. 启动与运行命令

以下命令在 **WSL2 Ubuntu 24.04** 中执行；`<REPO>` 为 `nav_project` 所在目录的 WSL 路径，
例如 `/mnt/c/Users/<user>/.../nav_project`。首次使用先拉取镜像：

```bash
docker pull ghcr.io/smbu-polarbear-robotics-team/rmu_gazebo_simulator:1.0.0
docker pull ghcr.io/smbu-polarbear-robotics-team/pb2025_sentry_nav:1.3.2
```

### 4.0 一键复现（推荐）

首次先准备本地仿真镜像（只需要一次）：

```bash
bash <REPO>/setup/prepare_sim_image.sh
```

之后可用一条命令依次完成三项任务（含重置仿真、启动导航、导出 TF、超时失败测试）：

```bash
bash <REPO>/setup/run_all.sh
```

也可以单独复现某一项任务：`setup/run_task1.sh`、`setup/run_task2.sh`、
`setup/run_task3.sh`。脚本会把运行记录写入 `results/`，`run_all.sh` 结束后自动运行
`scripts/verify_results.py` 做 46 项验收检查（也可单独在 Windows/WSL 下执行
`python scripts/verify_results.py`）。

### 4.1 仿真准备与启动

```bash
# 1) 从官方镜像生成带裁剪补丁的本地镜像 smbu_sim_nav:local
bash <REPO>/setup/prepare_sim_image.sh

# 2) 启动仿真容器（自动等待 Gazebo 场景加载并解除暂停）
bash <REPO>/setup/start_sim_container.sh
```

如果容器已经在运行，需要回到初始位姿时执行：

```bash
bash <REPO>/setup/reset_sim.sh
```

### 4.2 任务一：单点导航

```bash
# 启动导航栈（TF 全量透传）
bash <REPO>/setup/start_nav_container.sh ""

# 发送单点目标 (1.5, 0.0, yaw=0.0)，记录到 results/ 并打印 JSON
docker exec smbu_nav bash -lc '
  source /opt/ros/humble/setup.bash; source /root/ros_ws/install/setup.bash;
  python3 /workspace/scripts/nav_task.py \
    --xy-tol 0.15 --yaw-tol 0.15 --timeout 60 \
    --out /workspace/results/task1/run.json \
    single --goal "1.5,0.0,0.0"'
```

基线 TF 树导出（24 条变换）：

```bash
docker exec smbu_nav bash -lc '
  source /opt/ros/humble/setup.bash; source /root/ros_ws/install/setup.bash;
  python3 /workspace/scripts/tf_export.py --duration 2 --static-wait 30 --min-edges 24 \
    --out-prefix /workspace/results/task1/tf_before'
```

> `tf_export.py` 默认会先等待至少一条带 `static` 标记的 `tf_static` 边到达
> 且边数达到 `--min-edges`（任务一 24、任务二 8），最多等待 `--static-wait 30` 秒，
> 然后开始 2 秒采集。这样既避免静态 TF 尚未转发完成时漏静态边，也避免重定位
> `map->odom` 还没发布时漏动态边。每次导出的 `.txt` 中都会打印 `Static edges: N`。

### 4.3 任务二：停发非核心 TF

```bash
bash <REPO>/setup/reset_sim.sh

# 用 config/tf_block.txt 中的 16 个子帧启动过滤
bash <REPO>/setup/start_nav_container.sh "$(cat <REPO>/config/tf_block.txt | tr -d '\r\n')"

# 导出修改后的 TF 树（8 条变换）
docker exec smbu_nav bash -lc '
  source /opt/ros/humble/setup.bash; source /root/ros_ws/install/setup.bash;
  python3 /workspace/scripts/tf_export.py --duration 2 --static-wait 30 --min-edges 8 \
    --out-prefix /workspace/results/task2/tf_after'

# 用任务一的同一目标点复跑
docker exec smbu_nav bash -lc '
  source /opt/ros/humble/setup.bash; source /root/ros_ws/install/setup.bash;
  python3 /workspace/scripts/nav_task.py \
    --xy-tol 0.15 --yaw-tol 0.15 --timeout 60 \
    --out /workspace/results/task2/run.json \
    single --goal "1.5,0.0,0.0"'
```

### 4.4 任务三：路点导航

```bash
bash <REPO>/setup/reset_sim.sh
bash <REPO>/setup/start_nav_container.sh ""

docker exec smbu_nav bash -lc '
  source /opt/ros/humble/setup.bash; source /root/ros_ws/install/setup.bash;
  python3 /workspace/scripts/nav_task.py \
    --xy-tol 0.15 --yaw-tol 0.15 --timeout 60 \
    --out /workspace/results/task3/run.json \
    waypoints --waypoints "0.5,0.0,0.0;1.5,0.2,0.0;1.2,1.4,0.0;0.8,0.8,0.0"'
```

调用的是 SMBU 镜像自带的 `nav2_waypoint_follower`（`/red_standard_robot1/follow_waypoints`
action），并在 `config/nav2_params.yaml` 中把上游的 `stop_on_failure: false` 改为 `true`。
`scripts/nav_task.py waypoints` 只做客户端发送、逐点计时/误差记录和超时取消，不替代
waypoint follower 执行路点导航。

超时失败演示（把每点超时压到 2 s，让第 1 个路点超时）：

```bash
bash <REPO>/setup/reset_sim.sh
bash <REPO>/setup/start_nav_container.sh ""
docker exec smbu_nav bash -lc '
  source /opt/ros/humble/setup.bash; source /root/ros_ws/install/setup.bash;
  python3 /workspace/scripts/nav_task.py \
    --xy-tol 0.15 --yaw-tol 0.15 --timeout 2.0 \
    --out /workspace/results/task3_timeout/run.json \
    waypoints --waypoints "0.5,0.0,0.0;1.5,0.2,0.0;1.2,1.4,0.0;0.8,0.8,0.0"'
```

---

## 5. 运行记录

### 5.1 任务一：单点导航

- 输入：`map` 系目标点 `(1.5, 0.0, yaw=0.0)`；初始位姿约 `(0.0042, -0.0115, 0.0006)`；
  目标位于左侧空旷区，距最近障碍物约 1.2 m。
- 结果文件：`results/task1/run.json`。

| 字段 | 数值 |
| --- | --- |
| 目标点（map） | `(1.5, 0.0, yaw=0.0 rad)` |
| 初始位姿（map） | `(0.0042, -0.0115, yaw=0.0006 rad)` |
| 实际停止位姿（map, `base_footprint`） | `(1.4164, -0.0107, yaw=0.0004 rad)` |
| 位置误差 | `0.0843 m`（≤ 0.15 m） |
| 朝向误差 | `0.000412 rad` = `0.0236°`（≤ 0.15 rad） |
| 耗时（仿真时间） | `3.504 s` |
| 耗时（墙钟） | `6.493 s` |
| 动作结果 | `succeeded`；任务判定 `success` |

### 5.2 任务二：停发非核心 TF

- 修改前 TF 树：`results/task1/tf_before.txt`（24 条边，`.dot`/`.json` 同时提供）。
- 修改后 TF 树：`results/task2/tf_after.txt`（8 条边，`.dot`/`.json` 同时提供）。
- 停发清单与逐条依据：`docs/tf_analysis.md`（16 条，与 `config/tf_block.txt` 一一对应）。
- 完整分析（定位/代价地图/规划器/控制器各用哪些坐标系）见 `docs/tf_analysis.md` 第 1、2 节。
- 修改后同一目标点复跑：`results/task2/run.json`。

| 字段 | 修改前（任务一） | 修改后（任务二） |
| --- | --- | --- |
| TF 边数 | 24 | 8 |
| 目标点 | `(1.5, 0.0, yaw=0.0)` | `(1.5, 0.0, yaw=0.0)` |
| 实际停止位姿 | `(1.4164, -0.0107, yaw=0.0004)` | `(1.4237, -0.0090, yaw=0.0006)` |
| 位置误差 | `0.0843 m` | `0.0769 m` |
| 朝向误差 | `0.000412 rad` | `0.000563 rad` |
| 耗时（仿真 / 墙钟） | `3.504 s / 6.493 s` | `3.600 s / 6.312 s` |
| 动作结果 | `succeeded` / `success` | `succeeded` / `success` |

停发的 16 个子帧：
`armor_support_frame_0..3`、`armor_0..3`、`front_left_wheel`、`front_right_wheel`、
`rear_left_wheel`、`rear_right_wheel`、`front_rplidar_a2`、`light_indicator`、
`gimbal_pitch`、`speed_monitor`。
保留的 8 条：`map->odom`、`odom->base_footprint`、`base_footprint->chassis`、
`chassis->front_mid360`、`chassis->gimbal_yaw_odom`、`gimbal_yaw_odom->gimbal_pitch_odom`、
`gimbal_pitch_odom->gimbal_yaw`、`gimbal_yaw->gimbal_yaw_fake`。

### 5.3 任务三：路点导航

- 调用方式：`nav2_waypoint_follower` 的 `FollowWaypoints` action（见 4.4 节命令）。
- 路线：起点 `(0,0)` → `(0.5, 0.0)` → `(1.5, 0.2)` → `(1.2, 1.4)` → `(0.8, 0.8)`。
  第 1 点距起点 0.5 m；路线在第 2 点后右转向上，在第 3 点后折返左下，含两次转弯。
- 结果文件：`results/task3/run.json`。

| 序号 | 路点 (x, y, yaw) | 动作结果 | 位置误差 | 朝向误差 | 耗时（仿真） | 耗时（墙钟） | 实际到达位姿 (x, y) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 0 | `(0.5, 0.0, 0.0)` | `success` | `0.0924 m` | `0.00051 rad` | `2.684 s` | `4.792 s` | `(0.4081, -0.0095)` |
| 1 | `(1.5, 0.2, 0.0)` | `success` | `0.1275 m` | `0.00109 rad` | `4.174 s` | `7.759 s` | `(1.4660, 0.0771)` |
| 2 | `(1.2, 1.4, 0.0)` | `success` | `0.1198 m` | `0.00152 rad` | `10.548 s` | `19.687 s` | `(1.1803, 1.2818)` |
| 3 | `(0.8, 0.8, 0.0)` | `success` | `0.0776 m` | `0.00055 rad` | `3.252 s` | `5.730 s` | `(0.7957, 0.8775)` |

整条路线：`action_status = succeeded`，`missed_waypoints = []`，`all_success = true`，
`failure_index = null`，总耗时 `20.658 s`（仿真）/ `37.969 s`（墙钟），最终停在
`(0.7957, 0.8775, yaw≈0.0005)`。

> 单点仿真耗时与墙钟耗时比例会随 WSL2 下 `point_lio`/Nav2 与软件渲染的 CPU 竞争而变化
> （正常路段约 0.5×，个别阶段仿真时钟可短暂快于墙钟）；`run.json` 同时记录
> `elapsed_sim_s` 与 `elapsed_wall_s`，两者都是真实观测值。复现时允许因主机负载产生的耗时波动。

### 5.4 路点超时/失败即停验证

`results/task3_timeout/run.json`：每点超时设为 `2.0 s`，在第 0 个路点触发超时，
任务脚本取消 `FollowWaypoints` 目标。

| 字段 | 数值 |
| --- | --- |
| 初始位姿 | `(0.0042, -0.0114)` |
| 第 0 点结果 | `timeout`（`timed_out_index = 0`，`failure_index = 0`） |
| 第 1–3 点结果 | `not_attempted`（未继续执行） |
| 动作状态 | `canceled` |
| 取消后停止位姿 | `(0.2521, -0.0063)`；随后再次查询为 `(0.2530, -0.0061)`，已停住 |
| 总体结果 | `failed` |
| 总耗时 | 仿真 `1.649 s` / 墙钟 `3.019 s` |

---

## 6. 样例输入与预期输出

### 6.1 单点导航

输入：`single --goal "1.5,0.0,0.0" --xy-tol 0.15 --yaw-tol 0.15 --timeout 60`。

预期输出（关键字段，完整见 `results/task1/run.json`）：

```json
{
  "goal": {"x": 1.5, "y": 0.0, "yaw": 0.0},
  "tolerances": {"xy_m": 0.15, "yaw_rad": 0.15, "timeout_s": 60.0},
  "final_pose": {"x": 1.4164, "y": -0.0107, "yaw": 0.0004},
  "position_error_m": 0.0843,
  "heading_error_rad": 0.000412,
  "elapsed_sim_s": 3.504,
  "elapsed_wall_s": 6.493,
  "action_status": "succeeded",
  "within_tolerance": true,
  "result": "success"
}
```

### 6.2 路点导航

输入：`waypoints --waypoints "0.5,0.0,0.0;1.5,0.2,0.0;1.2,1.4,0.0;0.8,0.8,0.0" --timeout 60`。

预期输出（关键字段，完整见 `results/task3/run.json`）：

```json
{
  "tolerances": {"xy_m": 0.15, "yaw_rad": 0.15, "timeout_s_per_waypoint": 60.0},
  "waypoints": [
    {"index": 0, "result": "success", "position_error_m": 0.0924},
    {"index": 1, "result": "success", "position_error_m": 0.1275},
    {"index": 2, "result": "success", "position_error_m": 0.1198},
    {"index": 3, "result": "success", "position_error_m": 0.0776}
  ],
  "missed_waypoints": [],
  "all_success": true,
  "result": "success"
}
```

### 6.3 失败样例

输入：`waypoints --timeout 2.0`（同上路线）。

预期输出（关键字段，完整见 `results/task3_timeout/run.json`）：

```json
{
  "waypoints": [
    {"index": 0, "result": "timeout"},
    {"index": 1, "result": "not_attempted"},
    {"index": 2, "result": "not_attempted"},
    {"index": 3, "result": "not_attempted"}
  ],
  "timed_out_index": 0,
  "failure_index": 0,
  "action_status": "canceled",
  "result": "failed"
}
```

---

## 7. 验收对照

自动化验收：`python scripts/verify_results.py`（`run_all.sh` 末尾会自动执行），
当前共 **46 项检查全部 PASS**，覆盖：单点动作/误差/耗时字段与由位姿重算的一致性、
TF 树边数 24→8 及“删边集合 == 停发清单”、8 条核心边保留、静态边存在、
路点数/顺序/转角/每点误差、超时样例的 `timeout + not_attempted + canceled + 停住位置`。

- **任务一**：动作结果 `succeeded`；停止位置误差 `0.0843 m ≤ 0.15 m`，朝向误差
  `0.000412 rad ≤ 0.15 rad`；记录目标点、停止位姿、误差、耗时与动作结果（`results/task1/run.json`）。
- **任务二**：修改后 TF 树 8 条边与 16 条停发清单一致
  （`results/task2/tf_after.txt`、`config/tf_block.txt`、`docs/tf_analysis.md`）；
  同目标点复跑成功，误差 `0.0769 m / 0.000563 rad`（`results/task2/run.json`），
  停止点与任务一相差 `0.0075 m`，在允许的复跑波动范围内（< 0.05 m）。
- **任务三**：使用上游 `nav2_waypoint_follower` 的 `/follow_waypoints` 按序到达
  4 个路点；每点均在 0.15 m / 0.15 rad 内；失败/超时样例表现为取消后在失败位置停住、
  后续路点不执行，记录与实际一致（`results/task3/run.json`、`results/task3_timeout/run.json`）。
- **配置一致性**：三次任务共用 `config/project.yaml` 与 `config/nav2_params.yaml`；
  复跑时目标点误差/朝向误差稳定，耗时会随主机负载有小幅波动。

---

## 8. 设计说明与已知限制

1. **为什么任务二用 `tf_gate.py` 过滤，而不是删机器人描述里的 link？**
   上游机器人描述同时供 Gazebo 渲染、灯光控制器和机器人状态发布使用；
   直接删 link 会破坏仿真。本方案在仿真 TF 出口（`sim_tf`/`sim_tf_static`）加一个
   轻量转发节点，导航命名空间真正收到的 TF 图就是裁剪后的 8 条边，且可随时通过
   `TF_BLOCK` 切换回全量，便于做修改前后对照。
2. **为什么关闭云台自旋？**
   SMBU 哨兵栈的 `fake_vel_transform` 默认以 3.14 rad/s 自旋，并用
   `gimbal_yaw -> gimbal_yaw_fake` 抵消旋转，`yaw_goal_tolerance` 因此设为 6.28 rad。
   本任务要求评估朝向误差，所以把 `init_spin_speed` 设为 0 并把朝向容差收紧到 0.15 rad；
   这样 `base_footprint` 的 yaw 是物理朝向，朝向误差有明确意义。
3. **为什么所有目标 yaw 设为 0？**
   上游 `pb_omni_pid_pursuit_controller` 配置 `enable_rotation: false`，全向底盘只做
   平移控制、不旋转到目标朝向；起点朝向为 0，因此目标 yaw 取 0 时朝向误差自然保持在
   0.002 rad 以内。若需要任意终点朝向，应额外启用控制器旋转控制，这属于上游控制器
   参数/能力范围，本项目为保持“直接使用上游模块”未改动其控制律。
4. **WSL2 性能**：本机没有把 Gazebo 的 GPU 上下文稳定映射进容器（Mesa D3D12 在
   OGRE2 下出现纹理拷贝异常），最终采用 llvmpipe + 裁剪相机/第二机器人/小 GUI 的
   方案，仿真实时率约 0.5×。若在原生 Ubuntu 22.04 + NVIDIA GPU 上运行，可去掉
   `setup/start_sim.sh` 中的 `LIBGL_ALWAYS_SOFTWARE/GALLIUM_DRIVER=llvmpipe`
   并恢复相机/裁判系统，定位与导航代码和参数无需改动。
5. **静态 TF / 动态 TF 导出时机（已加固）**：早期版本在导航刚启动时立刻导出，曾只捕获到
   3 条动态边（`base_footprint -> chassis` 等静态边尚未到达）；也遇到重定位
   `map->odom` 尚未发布时导出的过滤树只有 7 条边。现在 `tf_export.py` 会先等待
   `--min-edges` 条边且至少一条 `static` 边到达（最多 `--static-wait 30` 秒），
   超时后仍会导出并在输出中标记 `Static edges: N`；记录中写入 `static_edges` 字段，
   `verify_results.py` 会检查修改前后两棵树都包含静态边、边数分别为 24/8，避免回归。
6. **路点失败/超时分类**：`nav_task.py waypoints` 区分 `timeout`（客户端单点超时并取消）、
   `failed`（Nav2 返回的 `missed_waypoints` 中第一个未到达路点）和 `not_attempted`
   （失败点之后未执行的路点），并在结果中增加 `failure_index`，`verify_results.py`
   对超时样例检查“第 0 点 timeout、其余 not_attempted、动作 canceled、机器人未到达且停住”。
7. **启动/复跑稳定性（本轮新增）**：
   - `nav_task.py` 在发送目标时若遇到 action server 刚激活短暂拒收，会间隔 1.5 s 重试
     最多 15 次（此前一键复跑中曾出现 `follow_waypoints goal rejected`）；
   - 发送首个目标前先等待 `map -> base_footprint` 稳定 1.5 s（位移 ≤ 0.04 m、yaw 差 ≤ 0.05 rad），
     避免重定位尚未收敛就下发目标导致首段路点异常缓慢（此前曾出现首点 60 s 超时）；
   - `reset_sim.sh` 改为 `docker stop -> 2 s 等待 -> start`，避免连续重启时新 Gazebo server
     挂到旧的 host IPC/Ignition transport 状态上，卡在 `Requesting list of world names`；
   - `run_task*.sh` 在容器内启用 `set -e`，Python 脚本失败会立即终止并返回非零，
     不再出现“旧结果文件没被覆盖、验收却通过”的假象。
