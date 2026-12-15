# 项目实践（一）——SMBU 仿真导航

本项目选择任务书中的**仿真导航**方向，在 SMBU 原仿真地图与导航栈上完成：

1. **任务一**：单点导航（目标点、停止位姿、位置/朝向误差、耗时、动作结果）。
2. **任务二**：停发非核心 TF（修改前后 TF 树、逐条依据、同目标点复跑）。
3. **任务三**：补完/使用 SMBU 自带的路点导航（≥4 个路点、顺序到达、失败即停并记录）。

在此基础上补了四项额外验证（见 5.4–5.7 节）：任意目标朝向（yaw=90°）、
Nav2 原生 `stop_on_failure` 规划失败、仿真时钟口径超时、TF 源头停发证据
（`sim_tf` 边数）。三项任务与额外测试由最终版脚本在同一次 `run_all.sh`
中统一复跑（`NAV_RUN_ID` 见 `results/manifest.json`），`verify_results.py`
共 118 项检查全部通过。

定位、全局规划、局部规划和底盘控制全部直接使用上游模块：`point_lio`、
`small_gicp_relocalization`、`terrain_analysis`、`terrain_analysis_ext`、
`nav2_theta_star_planner`、`pb_omni_pid_pursuit_controller`、
`velocity_smoother`、`fake_vel_transform`、`nav2_waypoint_follower`。本项目只做了
参数配置、仿真裁剪、TF 源头裁剪/转发和任务记录脚本，没有替换任何导航算法实现。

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
> 并把 Gazebo GUI 三维视图缩到 420×320，使 WSL2 下仿真实时率约 0.5×（见第 8 节第 4 条）。

### 相对上游的改动范围

| 位置 | 改动 | 原因 |
| --- | --- | --- |
| 仿真容器（`setup/patch_sim.py`） | `rmuc_2025` 只保留 `red_standard_robot1` | 上游 `pb2027` 配置也只启用红方机器人；减少一半渲染负载 |
| 仿真容器 | 删除机器人模型中的 `industrial_camera` 传感器 | 导航任务只用 MID360 雷达 + IMU，相机不参与任何话题 |
| 仿真容器 | `gui.config` 窗口/3D 视图缩为 420×320 | 降低 llvmpipe 软件渲染开销 |
| 仿真容器 | `robot_state_publisher` 的 TF 重映射为 `sim_tf` / `sim_tf_static` | 区分仿真源头 TF 与导航 TF，便于导出源头证据 |
| 仿真容器（`setup/patch_sim.py` 注入） | `TF_SOURCE_PRUNE=1` 时裁剪 RSP 专用 `robot_description`（删 16 个非核心 link/joint） | 任务二在发布源头停发非核心 TF；Gazebo spawn 的 SDF 不变，物理/传感器不受影响 |
| 仿真容器 | 不启动 `referee_system` | 导航任务不使用裁判系统 |
| `config/nav2_params.yaml` | `fake_vel_transform.init_spin_speed: 3.14 -> 0.0` | 关闭哨兵自旋；否则 `gimbal_yaw_fake` 始终抵消底盘旋转，朝向误差没有物理意义 |
| `config/nav2_params.yaml` | `general_goal_checker.xy_goal_tolerance: 0.15 -> 0.10`，`yaw_goal_tolerance: 6.28 -> 0.10` | 上游 6.28 rad 等于不约束朝向；内部目标容差收紧到 0.10 m / 0.10 rad（严于 0.15 m / 0.15 rad 的验收记录口径），让实际停车留出安全裕度 |
| `config/nav2_params.yaml` | `waypoint_follower.stop_on_failure: false -> true` | 任务书要求任一路点失败或超时就在失败位置停止 |
| `config/nav2_params.yaml` | 控制器速度/加速度下调（`v_linear_{min,max}: ±2.5 -> ±0.8 m/s`，`min_approach_linear_velocity: 0.5 -> 0.2`，`approach_velocity_scaling_dist: 1.0 -> 1.5`；`velocity_smoother` 线速度 ±2.5 -> ±0.8、`max_accel: [4.5,4.5,5.0] -> [1.5,1.5,5.0]`、`max_decel: [-4.5,-4.5,-5.0] -> [-2.0,-2.0,-5.0]`） | 上游全速控制器在 0.15 m 容差下会因惯性冲过目标约 0.6 m；降速后停车误差稳定在 0.15 m 内 |
| `config/nav2_params.yaml` | `enable_rotation: true`，`rotation_kp/ki/kd: 3.0/0.1/0.3 -> 1.2/0.0/0.1`，`v_angular_min/max: ±3.0 -> ±0.5`，`velocity_smoother` 角速度 ±3.0 -> ±0.5 | 上游旋转增益在 90° 目标下过冲到约 164°；调温和后任意朝向能力直接并入主配置，三项任务与 yaw=90° 测试共用同一套参数 |
| `config/nav2_params.yaml` | `bt_navigator.default_nav_to_pose_bt_xml` 改用 Nav2 自带无 recovery 的 `navigate_w_replanning_only_if_goal_is_updated.xml` | 路点失败时立即结束，避免上游 recovery BT 的 BackUp 让机器人在失败后游走数米，满足“失败位置停止”；上游 recovery BT 备份在 `config/nav2_params_upstream.yaml` |
| 新增脚本 | `tf_gate.py`、`tf_export.py`、`nav_task.py`、`verify_results.py`、`write_manifest.py`、`project.yaml`、`tf_block.txt`、`setup/*`、`tests/` | TF 转发/导出、任务记录、验收、运行溯源与一键复现 |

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
│   └── map/{rmuc_2025.yaml,rmuc_2025.pgm}  # 上游原地图配置与栅格图
├── scripts/
│   ├── nav_task.py                  # 任务一/二单点、任务三路点运行与记录
│   ├── tf_export.py                 # TF 树导出（txt/json/dot，自动等待静态 TF）
│   ├── tf_gate.py                   # TF 过滤/转发节点
│   ├── verify_results.py            # 自动验收检查（118 项）
│   ├── write_manifest.py            # 写 results/manifest.json（run_id + 文件哈希）
│   └── status_nav.sh / check_sim.sh / measure_rtf.sh  # 调试辅助
├── setup/
│   ├── preflight.sh                 # WSL 环境/Docker/镜像/WSLg/磁盘预检
│   ├── prepare_sim_image.sh         # 从官方镜像生成打补丁的 smbu_sim_nav:local
│   ├── start_sim_container.sh       # 启动仿真容器
│   ├── start_nav_container.sh       # 启动导航容器（可带 TF_BLOCK）
│   ├── reset_sim.sh                 # 重置仿真到初始位姿
│   ├── run_task1.sh / run_task2.sh / run_task3.sh  # 三项任务的一键复现
│   ├── run_extra_yaw.sh             # 任意朝向额外测试
│   ├── run_all.sh                   # 统一复跑全部 + manifest + 自动验收
│   ├── start_sim.sh / start_nav.sh  # 容器内入口脚本
│   └── patch_sim.py                 # 仿真容器补丁
├── docs/
│   └── tf_analysis.md               # 帧依赖、模块用帧、16 条停发依据
├── tests/                           # 纯 Python 单元测试（16 项，无需 ROS）
└── results/
    ├── manifest.json                # 本次统一复跑的 run_id 与文件哈希
    ├── task1/{run.json,tf_before.*,sim_tf_before.*}
    ├── task2/{run.json,tf_after.*,sim_tf_after.*}
    ├── task3/run.json
    ├── task3_timeout/run.json       # 墙钟超时样例
    ├── task3_timeout_sim/run.json   # 仿真时钟超时样例
    ├── task3_failure/run.json       # Nav2 原生失败样例
    └── extra_yaw/run.json           # yaw=90° 额外测试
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
      xy_goal_tolerance: 0.10
      yaw_goal_tolerance: 0.10

waypoint_follower:
  ros__parameters:
    use_sim_time: True
    loop_rate: 20
    stop_on_failure: true
    waypoint_task_executor_plugin: "wait_at_waypoint"
    wait_at_waypoint:
      plugin: "nav2_waypoint_follower::WaitAtWaypoint"
      enabled: True
      waypoint_pause_duration: 800
```

**本项目任务级配置（`config/project.yaml` 原文摘录）**

```yaml
navigation:
  goal_frame: map                          # 三项任务相同
  position_tolerance_m: 0.15
  heading_tolerance_rad: 0.15
  single_point_timeout_s: 60.0             # 单点超时（默认墙钟秒；--timeout-clock sim 时为仿真秒）
  waypoint_timeout_s: 60.0                 # 每个路点的超时（同上口径）
  timeout_clock: wall                      # wall=墙钟（默认）；sim=ROS /clock 仿真时间，见 README
  waypoint_pause_ms: 800
  stop_on_failure: true                    # 上游 1.3.2 为 false；任务要求失败即停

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
| 位置容差（验收/记录） | 0.15 m；controller 内部 `xy_goal_tolerance` 收紧为 `0.10 m` |
| 朝向容差（验收/记录） | 0.15 rad（约 8.6°）；controller 内部 `yaw_goal_tolerance` 为 `0.10 rad` |
| 单点超时 | 60 s（默认墙钟；`--timeout-clock sim` 时为仿真秒） |
| 路点单点超时 | 60 s/路点（同上口径；超时样例为 2 s） |
| 路点暂停 | 800 ms（上游 200 ms；加长以保证每个路点有停稳位姿采样） |
| 失败策略 | `stop_on_failure: true`（原生失败见 5.5）；客户端超时则由任务脚本 `cancel_goal_async` 取消（5.4） |

---

## 4. 启动与运行命令

以下命令在 **WSL2 Ubuntu 24.04** 中执行；`<REPO>` 为 `nav_project` 所在目录的 WSL 路径，
本机桌面路径为 `/mnt/c/Users/ziquweimo/Desktop/nav_project`；脚本均按自身位置推导路径，换目录/换机器后把下方示例中的 `<REPO>` 替换为实际 WSL 路径即可。首次使用先拉取镜像：

```bash
docker pull ghcr.io/smbu-polarbear-robotics-team/rmu_gazebo_simulator:1.0.0
docker pull ghcr.io/smbu-polarbear-robotics-team/pb2025_sentry_nav:1.3.2
```

### 4.0 一键复现（推荐）

开始前可先做一次非破坏性环境预检（Docker、三份镜像、WSLg X11、磁盘、Python）：

```bash
bash <REPO>/setup/preflight.sh
```

首次先准备本地仿真镜像（只需要一次）：

```bash
bash <REPO>/setup/prepare_sim_image.sh
```

之后可用一条命令依次完成三项任务与额外测试（每项重建仿真/导航容器、
导出 TF、超时与原生失败样例、任意 yaw），统一打上同一个 `NAV_RUN_ID`：

```bash
bash <REPO>/setup/run_all.sh
```

也可以单独复现某一项：`setup/run_task1.sh`、`setup/run_task2.sh`、
`setup/run_task3.sh`（含墙钟/sim 超时与原生失败）、`setup/run_extra_yaw.sh`。
脚本会把运行记录写入 `results/`，每个 `run.json` 带 `meta`（开始时间、
`run_id`、`nav_task.py` 哈希、超时口径）；`run_all.sh` 结束后写
`results/manifest.json`（run_id + 全部结果文件 SHA-256）并自动运行
`scripts/verify_results.py` 做 118 项验收检查，含 manifest 哈希/新鲜度校验，
旧结果文件顶替会被查出（也可单独执行 `python scripts/verify_results.py`；
单独重跑某一项后需重跑 `run_all.sh` 刷新 manifest）。纯 Python 单元测试：
`bash tests/run_tests.sh`（16 项，无需 ROS）。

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
# 启动仿真（全量 TF）与导航栈（TF 全量透传）
TF_SOURCE_PRUNE=0 bash <REPO>/setup/start_sim_container.sh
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
> 且边数达到 `--min-edges`（导航 TF 任务一 24、任务二 8；源头 `sim_tf`
> 分别为 21、5，加 `--tf-topic .../sim_tf --tf-static-topic .../sim_tf_static`），
> 最多等待 `--static-wait 30` 秒，
> 然后开始 2 秒采集。这样既避免静态 TF 尚未转发完成时漏静态边，也避免重定位
> `map->odom` 还没发布时漏动态边。每次导出的 `.txt` 中都会打印 `Static edges: N`。

### 4.3 任务二：停发非核心 TF

```bash
# 源头停发：仿真以 TF_SOURCE_PRUNE=1 启动，RSP 的 robot_description
# 已裁掉 config/tf_block.txt 的 16 个子帧，sim_tf 只剩 5 条核心边；
# tf_gate 只做 sim_tf -> tf 转发（空 block 列表）
TF_SOURCE_PRUNE=1 bash <REPO>/setup/start_sim_container.sh
bash <REPO>/setup/start_nav_container.sh ""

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
# 重建仿真（全量 TF）与导航，避免沿用任务二的源头裁剪状态
TF_SOURCE_PRUNE=0 bash <REPO>/setup/start_sim_container.sh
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
TF_SOURCE_PRUNE=0 bash <REPO>/setup/start_sim_container.sh
bash <REPO>/setup/start_nav_container.sh ""
docker exec smbu_nav bash -lc '
  source /opt/ros/humble/setup.bash; source /root/ros_ws/install/setup.bash;
  python3 /workspace/scripts/nav_task.py \
    --xy-tol 0.15 --yaw-tol 0.15 --timeout 2.0 \
    --out /workspace/results/task3_timeout/run.json \
    waypoints --waypoints "0.5,0.0,0.0;1.5,0.2,0.0;1.2,1.4,0.0;0.8,0.8,0.0"'
```

仿真时钟口径超时（`--timeout-clock sim`，2 仿真秒/路点；仿真约 0.5× 墙钟，
墙钟耗时相应更长）：同上命令加 `--timeout-clock sim`，输出
`results/task3_timeout_sim/run.json`。

Nav2 原生失败（index 1 路点 `(0.0,-1.5)` 落在静态障碍占用格内，规划必失败；
主配置 `nav2_params.yaml` 本身已采用 Nav2 自带无 recovery 的 BT，见 5.5 节）：

```bash
TF_SOURCE_PRUNE=0 bash <REPO>/setup/start_sim_container.sh
bash <REPO>/setup/start_nav_container.sh ""
docker exec smbu_nav bash -lc '
  source /opt/ros/humble/setup.bash; source /root/ros_ws/install/setup.bash;
  python3 /workspace/scripts/nav_task.py --xy-tol 0.15 --yaw-tol 0.15 --timeout 90 \
    --out /workspace/results/task3_failure/run.json \
    waypoints --waypoints "0.5,0.0,0.0;0.0,-1.5,0.0;1.2,1.4,0.0;0.8,0.8,0.0"'
```

任意朝向额外测试（yaw=90°，与主任务共用主配置，见 5.6 节）：

```bash
bash <REPO>/setup/run_extra_yaw.sh
```

---

## 5. 运行记录

以下数字来自最终版脚本的一次统一复跑：`bash setup/run_all.sh`，
`NAV_RUN_ID=20261215T202746-4464`，完成于 2026-12-15T12:32:37.764416+00:00（UTC），
`results/manifest.json` 记录了每个结果文件的 SHA-256 与 `nav_task.py` 哈希；
每个 `run.json` 的 `meta.run_id` 与之一致。`verify_results.py` 118 项全 PASS。

### 5.1 任务一：单点导航

- 输入：`map` 系目标点 `(1.5, 0.0, yaw=0.0)`；初始位姿约
  `(0.0040, -0.0115, 0.0006)`；
  目标位于左侧空旷区，距最近障碍物约 1.2 m。
- 结果文件：`results/task1/run.json`。

| 字段 | 数值 |
| --- | --- |
| 目标点（map） | `(1.5, 0.0, yaw=0.0 rad)` |
| 初始位姿（map） | `(0.0040, -0.0115, yaw=0.0006 rad)` |
| 实际停止位姿（map, `base_footprint`） | `(1.4535, -0.0091, yaw=0.0005 rad)` |
| 位置误差 | `0.0474 m`（≤ 0.15 m） |
| 朝向误差 | `0.000458 rad` = `0.0262°`（≤ 0.15 rad） |
| 耗时（仿真时间） | `3.650 s` |
| 耗时（墙钟） | `9.106 s` |
| 动作结果 | `succeeded`；任务判定 `success` |

### 5.2 任务二：停发非核心 TF（源头停发）

- 修改前：导航 TF `results/task1/tf_before.txt`（24 条边），仿真源头
  `results/task1/sim_tf_before.txt`（`sim_tf` 21 条 RSP 边）。
- 修改后：导航 TF `results/task2/tf_after.txt`（8 条边），仿真源头
  `results/task2/sim_tf_after.txt`（`sim_tf` 只剩 5 条核心 RSP 边）。
  即 16 条非核心变换在 `robot_state_publisher` 源头就不再发布，
  不是导航边界过滤（`tf_gate.py` 本任务只转发，空 block 列表）。
- 停发清单与逐条依据：`docs/tf_analysis.md`（16 条，与 `config/tf_block.txt` 一一对应）。
- 修改后同一目标点复跑：`results/task2/run.json`。

| 字段 | 修改前（任务一） | 修改后（任务二） |
| --- | --- | --- |
| 导航 TF 边数 / 源头 `sim_tf` 边数 | 24 / 21 | 8 / 5 |
| 目标点 | `(1.5, 0.0, yaw=0.0)` | `(1.5, 0.0, yaw=0.0)` |
| 实际停止位姿 | `(1.4535, -0.0091, yaw=0.0005)` | `(1.5241, -0.0088, yaw=0.0004)` |
| 位置误差 | `0.0474 m` | `0.0257 m` |
| 朝向误差 | `0.000458 rad` | `0.000440 rad` |
| 耗时（仿真 / 墙钟） | `3.650 s / 9.106 s` | `3.865 s / 8.062 s` |
| 动作结果 | `succeeded` / `success` | `succeeded` / `success` |

两次停止点相差 `0.0707 m`（位置误差分别为 `0.0474 m`、`0.0257 m`；
独立复跑的停止点差异在历次统一复跑中观测到 0.001–0.105 m，验收阈值取位置容差 0.15 m）。

停发的 16 个子帧：
`armor_support_frame_0..3`、`armor_0..3`、`front_left_wheel`、`front_right_wheel`、
`rear_left_wheel`、`rear_right_wheel`、`front_rplidar_a2`、`light_indicator`、
`gimbal_pitch`、`speed_monitor`。
保留的 8 条导航 TF：`map->odom`、`odom->base_footprint`、`base_footprint->chassis`、
`chassis->front_mid360`、`chassis->gimbal_yaw_odom`、`gimbal_yaw_odom->gimbal_pitch_odom`、
`gimbal_pitch_odom->gimbal_yaw`、`gimbal_yaw->gimbal_yaw_fake`
（其中 RSP 源头 5 条，其余 3 条由定位/`fake_vel_transform` 发布）。

### 5.3 任务三：路点导航

- 调用方式：`nav2_waypoint_follower` 的 `FollowWaypoints` action（见 4.4 节命令）。
- 路线：起点 `(0,0)` → `(0.5, 0.0)` → `(1.5, 0.2)` → `(1.2, 1.4)` → `(0.8, 0.8)`。
  第 1 点距起点 0.5 m；路线在第 2 点后右转向上，在第 3 点后折返左下，含两次转弯。
  路线位于起点附近空旷区，未穿越狭窄通道/动态障碍（任务书只要求 ≥4 点、
  首点近起点、至少一次转弯；范围如实写明，见第 8 节）。
- 结果文件：`results/task3/run.json`。

| 序号 | 路点 (x, y, yaw) | 动作结果 | 位置误差 | 朝向误差 | 耗时（仿真） | 耗时（墙钟） | 实际到达位姿 (x, y) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 0 | `(0.5, 0.0, 0.0)` | `success` | `0.0083 m` | `0.00044 rad` | `3.500 s` | `6.892 s` | `(0.4999, -0.0083)` |
| 1 | `(1.5, 0.2, 0.0)` | `success` | `0.1034 m` | `0.00139 rad` | `4.928 s` | `10.082 s` | `(1.5081, 0.0969)` |
| 2 | `(1.2, 1.4, 0.0)` | `success` | `0.0690 m` | `0.00236 rad` | `12.743 s` | `27.880 s` | `(1.1995, 1.3310)` |
| 3 | `(0.8, 0.8, 0.0)` | `success` | `0.0479 m` | `0.00051 rad` | `3.217 s` | `7.485 s` | `(0.8236, 0.8418)` |

整条路线：`action_status = succeeded`，`missed_waypoints = []`，`all_success = true`，
`failure_index = null`，总耗时 `24.388 s`（仿真）/
`52.338 s`（墙钟），最终停在
`(0.8236, 0.8418)`。最大位置误差
`0.1034 m`，距 0.15 m 容差的裕度
`0.0466 m`。`WaitAtWaypoint` 暂停已由 200 ms 加长到 800 ms，4 个路点的
`error_basis` 全部为 `completion_pose`（停稳位姿采样），不再依赖 `best_sample`。

> 单点仿真耗时与墙钟耗时比例会随 WSL2 下 `point_lio`/Nav2 与软件渲染的 CPU 竞争而变化
> （正常路段约 0.5×，个别阶段仿真时钟可短暂快于墙钟）；`run.json` 同时记录
> `elapsed_sim_s` 与 `elapsed_wall_s`，两者都是真实观测值。复现时允许因主机负载产生的耗时波动。
> 逐点耗时由 feedback 的 `current_waypoint` 切换与 TF 采样推得，不是硬件级时间戳。

### 5.4 路点超时/失败即停验证（墙钟与仿真时钟两种口径）

墙钟口径 `results/task3_timeout/run.json`：每点超时 `2.0 s`（墙钟），
第 0 个路点触发超时，任务脚本取消 `FollowWaypoints` 目标。

| 字段 | 数值 |
| --- | --- |
| 初始位姿 | `(0.0041, -0.0114)` |
| 第 0 点结果 | `timeout`（`timed_out_index = 0`，`failure_index = 0`） |
| 第 1–3 点结果 | `not_attempted`（未继续执行） |
| 动作状态 | `canceled` |
| 取消后停止位姿 | `(0.2295, -0.0067)`，未到达第 0 点 |
| 总体结果 | `failed` |
| 总耗时 | 仿真 `1.521 s` / 墙钟 `3.027 s` |

仿真时钟口径 `results/task3_timeout_sim/run.json`：`--timeout-clock sim`，
每点超时 `2.0` 仿真秒。由于 800 ms 路点暂停后第 0 点能在 2 仿真秒内到达，
本次在第 1 点（index 1）触发超时：第 0 点 `success`（位置误差 `0.0125 m`），
第 1 点 `timeout`（`timed_out_index = 1`、`failure_index = 1`），
第 2–3 点 `not_attempted`；动作 `canceled`、总体 `failed`，
停止位姿 `(1.2290, 0.0457)`，总耗时仿真 `5.978 s` / 墙钟 `12.286 s`。
`meta.timeout_clock` 记录口径，`verify_results.py` 对此有专门检查
（要求超时点之前均已成功、之后均未执行，不强制超时一定发生在第 0 点）。

### 5.5 Nav2 原生失败验证（stop_on_failure）

`results/task3_failure/run.json`：路线
`(0.5,0.0) → (0.0,-1.5) → (1.2,1.4) → (0.8,0.8)`，index 1 路点位于
`rmuc_2025.pgm` 静态障碍占用格内（该像素值为 0；其 0.6 m 见方邻域 169 个采样点中 153 个为占用格），规划必然失败。
客户端超时放宽到 90 s 作兜底，实际由 Nav2 原生失败结束：

| 字段 | 数值 |
| --- | --- |
| 第 0 点 | `success`，位置误差 `0.0221 m` |
| 第 1 点（障碍内） | `failed`（`failure_index = 1`，`timed_out_index = null`，非客户端超时） |
| 第 2–3 点 | `not_attempted` |
| `missed_waypoints` | `[1]` |
| 动作状态 | `aborted`（waypoint_follower 原生终止：日志 `Failed to process waypoint 1 ... stop on failure is enabled`；planner 日志 `Either of the start or goal pose are an obstacle!`） |
| 停止位姿 | `(0.4835, -0.0091)`，距上一路点约 0.02 m，停在失败位置 |
| 总耗时 | 仿真 `3.508 s` / 墙钟 `7.721 s` |

配置说明：**主配置 `config/nav2_params.yaml` 本身**已把
`bt_navigator.default_nav_to_pose_bt_xml` 设为 Nav2 自带无 recovery 的
`navigate_w_replanning_only_if_goal_is_updated.xml`，因此本样例与任务一/二/三
共用同一套参数，不再需要隔离配置文件。上游 recovery BT（10 次重试、
RoundRobin 清代价地图/BackUp 1.0 m）在试跑中会让机器人 recovery 游走到
距不可达点 4.1 m 外才 abort，无法满足“失败位置停止”；改用无 recovery BT 后
失败立即原生 abort 并停在失败位置。上游 recovery BT 仍完整备份在
`config/nav2_params_upstream.yaml`；规划器/控制器/代价地图/`stop_on_failure=true`
均保持上游实现。

### 5.6 任意朝向额外测试（yaw = 90°）

主配置 `config/nav2_params.yaml` 已启用温和旋转（`enable_rotation: true`，
`rotation_kp/ki/kd = 1.2/0.0/0.1`，角速度上限 0.5 rad/s），因此本测试与
三项任务共用同一套参数，不再有隔离旋转参数文件。目标 `(1.5, 0.0, yaw=1.5708)`，
结果 `results/extra_yaw/run.json`：

| 字段 | 数值 |
| --- | --- |
| 实际停止位姿 | `(1.4725, 0.0249, yaw=1.6724 rad = 95.82°)` |
| 位置误差 | `0.0370 m`（≤ 0.15 m） |
| 朝向误差 | `0.101562 rad`（≤ 0.15 rad） |
| 耗时 | 仿真 `6.548 s` / 墙钟 `13.934 s` |
| 动作状态 | `canceled`（`early_stopped_on_tolerance = true`，见下） |
| 任务判定 | `success`（以物理底盘位姿 `base_footprint` 为判据） |

> 停靠阈值 `early_stop_thresholds = {xy_m: 0.06, yaw_rad: 0.06}`（验收口径仍为
> 0.15 / 0.15）：yaw=90° 测试位置误差 `0.0370 m`、朝向误差 `0.101562 rad`，
> 距 0.15 rad 容差裕度约 `0.0484 rad`。

为什么动作状态是 `canceled` 而非 `succeeded`：Nav2 目标检查器看的是
`gimbal_yaw_fake` 基座系，`fake_vel_transform` 把该系 yaw 恒定抵消为约 0，
因此目标 yaw=90° 时检查器永远判不到达，即使物理底盘已转到位。
`nav_task.py --early-stop-on-tolerance` 轮询物理位姿，稳定进入更严的停靠阈值
（`--early-stop-xy-tol 0.06 --early-stop-yaw-tol 0.06`）后取消目标并主动刹车
（持续发零速），判定以物理位姿误差为准，动作状态如实记录；`early_stop_thresholds`
字段记录实际使用的停靠阈值。
试跑证据：上游旋转增益（kp=3.0、角速度上限 3.0）下底盘过冲到约 164°；
主配置把旋转回路调温和（kp=1.2、ki=0、kd=0.1、角速度上限 0.5）后，
三项任务与 yaw=90° 测试共用同一份参数并稳定收敛。

### 5.7 运行溯源

每个 `run.json` 含 `meta`：`started_at`（UTC）、`run_id`（同一次
`run_all.sh` 共享）、`nav_task_sha256`、`timeout_clock`。
`results/manifest.json` 记录 run_id、完成时间、git commit（复跑时
工作树的 HEAD）与全部结果文件（含 TF 的 txt/dot/json）SHA-256。
本次统一复跑的 `git_commit = b4cf5b7` 是生成结果时的**代码提交**；结果文件
随后作为单独提交写入仓库，因此最终 `HEAD` 会领先于它若干仅涉及 `results/`、
README 与测试/验收脚本的 commit，`manifest.git_commit` 是最终 HEAD 的祖先
而不是相等。`verify_results.py`
检查各记录 run_id 与 manifest 一致、各文件 SHA-256 未变以及 `nav_task.py` 哈希
匹配，不要求 `manifest.git_commit == HEAD`；单独重跑某项后旧 manifest 会校验
失败，须重跑 `run_all.sh`。

---

## 6. 样例输入与预期输出

### 6.1 单点导航

输入：`single --goal "1.5,0.0,0.0" --xy-tol 0.15 --yaw-tol 0.15 --timeout 60`。

预期输出（关键字段，完整见 `results/task1/run.json`）：

```json
{
  "goal": {"x": 1.5, "y": 0.0, "yaw": 0.0},
  "tolerances": {"xy_m": 0.15, "yaw_rad": 0.15, "timeout_s": 60.0},
  "final_pose": {"x": 1.4535, "y": -0.0091, "yaw": 0.0005},
  "position_error_m": 0.0474,
  "heading_error_rad": 0.000458,
  "elapsed_sim_s": 3.650,
  "elapsed_wall_s": 9.106,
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
    {"index": 0, "result": "success", "position_error_m": 0.0083},
    {"index": 1, "result": "success", "position_error_m": 0.1034},
    {"index": 2, "result": "success", "position_error_m": 0.0690},
    {"index": 3, "result": "success", "position_error_m": 0.0479}
  ],
  "missed_waypoints": [],
  "all_success": true,
  "result": "success"
}
```

### 6.3 失败样例

输入：`waypoints --timeout 2.0`（同上路线，墙钟口径）。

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

原生失败样例（障碍内路点，完整见 `results/task3_failure/run.json`）：
`missed_waypoints=[1]`、`failure_index=1`、`timed_out_index=null`、
`action_status="aborted"`，第 1 点 `failed`、其后 `not_attempted`。

---

## 7. 验收对照

自动化验收：`python scripts/verify_results.py`（`run_all.sh` 末尾会自动执行），
当前共 **118 项检查全部 PASS**，覆盖：单点动作/误差/耗时字段与由位姿重算的一致性、
TF 树边数 24→8 及“删边集合 == 停发清单”、8 条核心边保留、静态边存在、
源头 `sim_tf` 边数 21→5 及裁剪集合 == 停发清单、路点数/顺序/转角/每点误差、
墙钟与仿真时钟超时样例、原生失败样例（`failed + missed + aborted + 停在失败位置`）、
任意 yaw 样例、manifest run_id/哈希新鲜度、每个成功路点的 `error_basis` 标注、
以及 README 与 manifest run_id/关键结果数字的同步校验。纯 Python 单元测试
`bash tests/run_tests.sh` 共 16 项（tf_gate 过滤、nav_task 纯函数与超时口径、
verify 误差重算、URDF 裁剪、旋转参数生成、manifest 路径 POSIX 回归），无需 ROS 即可运行。

- **任务一**：动作结果 `succeeded`；停止位置误差 `0.0474 m ≤ 0.15 m`，朝向误差
  `0.000458 rad ≤ 0.15 rad`；记录目标点、停止位姿、误差、耗时与动作结果（`results/task1/run.json`）。
- **任务二**：修改后导航 TF 树 8 条边、源头 `sim_tf` 5 条边，与 16 条停发清单一致
  （`results/task2/tf_after.txt`、`results/task2/sim_tf_after.txt`、`config/tf_block.txt`、`docs/tf_analysis.md`）；
  同目标点复跑成功，误差 `0.0257 m / 0.000440 rad`（`results/task2/run.json`），
  停止点与任务一相差 `0.0707 m`（< 位置容差 0.15 m）。
- **任务三**：使用上游 `nav2_waypoint_follower` 的 `/follow_waypoints` 按序到达
  4 个路点；每点均在 0.15 m / 0.15 rad 内；超时样例（墙钟与仿真时钟）表现为取消后
  在失败位置停住、后续路点不执行；原生失败样例表现为 `aborted + missed=[1]`、
  后续不执行、停在失败位置，记录与实际一致
  （`results/task3/run.json`、`results/task3_timeout*/run.json`、`results/task3_failure/run.json`）。
- **额外验证**：任意 yaw=90° 物理朝向误差 `0.101562 rad`（5.6 节，与主任务共用主配置）。
- **配置一致性**：三项任务、原生失败样例与 yaw=90° 测试全部共用
  `config/project.yaml` 与 `config/nav2_params.yaml`，不再有隔离参数文件；
  统一复跑 run_id `20261215T202746-4464`，manifest 哈希校验通过；
  耗时随主机负载波动。

---

## 8. 设计说明与已知限制

1. **任务二为什么能在源头停发？** `spawn_robots.launch.py` 中 Gazebo spawn
   使用原始 SDF 字符串，`robot_state_publisher` 使用由 SDF 派生的 URDF，
   两者不是同一份描述。`TF_SOURCE_PRUNE=1` 时只裁剪 RSP 专用 URDF，
   Gazebo 物理/传感器/控制器仍看到完整机器人，RSP 从源头不再发布 16 条
   非核心变换（`sim_tf` 21→5 条为证）。`tf_gate.py` 保留为话题转发与
   对照/兜底过滤路径，任务二实际以空 block 列表运行。
2. **为什么关闭云台自旋？**
   SMBU 哨兵栈的 `fake_vel_transform` 默认以 3.14 rad/s 自旋，并用
   `gimbal_yaw -> gimbal_yaw_fake` 抵消旋转，`yaw_goal_tolerance` 因此设为 6.28 rad。
   本任务要求评估朝向误差，所以把 `init_spin_speed` 设为 0 并把朝向容差收紧到 0.15 rad；
   这样 `base_footprint` 的 yaw 是物理朝向，朝向误差有明确意义。
3. **主任务目标 yaw 为什么都是 0？任意朝向验证了吗？**
   主配置已启用温和旋转控制（`enable_rotation: true`），任意朝向能力已并入
   主配置本身；三项任务的目标 yaw 取 0 是为了与验收容差/记录口径一致，
   yaw=90° 已在同一份主配置下验证（5.6 节，朝向误差 0.101562 rad）。
   注意 Nav2 目标检查器看 `gimbal_yaw_fake` 系，该系 yaw 被恒定抵消，
   任意 yaw 目标的动作状态只能靠物理位姿判定（已如实记录 `canceled`）。
4. **WSL2 性能与仿真裁剪**：本机没有把 Gazebo 的 GPU 上下文稳定映射进容器
   （Mesa D3D12 在 OGRE2 下出现纹理拷贝异常），最终采用 llvmpipe + 裁剪
   相机/第二机器人/裁判系统/小 GUI 的方案，仿真实时率约 0.5×，完整
   `run_all.sh` 约 4–5 分钟。结果只覆盖 `rmuc_2025` 单机器人，不能证明
   其他地图、多机器人或真实 GPU 环境下同样表现。若在原生 Ubuntu 22.04 +
   NVIDIA GPU 上运行，可去掉 `setup/start_sim.sh` 中的
   `LIBGL_ALWAYS_SOFTWARE/GALLIUM_DRIVER=llvmpipe` 并恢复相机/裁判系统，
   定位与导航代码和参数无需改动。首次运行需能访问 GHCR 拉取镜像
   （仿真约 4.8 GB、导航约 6.9 GB）并运行 `prepare_sim_image.sh` 生成
   本地补丁镜像 `smbu_sim_nav:local`；脚本按自身位置推导路径，
   `<REPO>` 示例为桌面路径，换目录后命令中的路径需同步替换。
5. **静态 TF / 动态 TF 导出时机（已加固）**：早期版本在导航刚启动时立刻导出，曾只捕获到
   3 条动态边（静态边尚未到达）；也遇到重定位 `map->odom` 尚未发布时
   过滤树只有 7 条边。现在 `tf_export.py` 会先等待 `--min-edges` 条边且
   至少一条 `static` 边到达（最多 `--static-wait 30` 秒），超时后仍会导出
   并在输出中标记 `Static edges: N`；`verify_results.py` 检查修改前后
   导航树与源头树边数分别为 24/8 与 21/5，避免回归。
6. **路点失败/超时分类**：`nav_task.py waypoints` 区分 `timeout`（客户端单点超时并取消）、
   `failed`（Nav2 返回的 `missed_waypoints` 中第一个未到达路点）和 `not_attempted`
   （失败点之后未执行的路点），并记录 `failure_index`。超时口径可选
   `--timeout-clock wall|sim`（默认 wall，历史口径不变；sim 用 `/clock`
   仿真秒，两种口径都有样例与验收检查）。逐点到达位姿取采样到的最近位姿，
   避免 feedback 切换瞬间机器人已越过容差窗导致误记。每个路点新增
   `error_basis` 字段，明确标注误差来源：`completion_pose`（完成/停稳位姿）或
   `best_sample`（仅当停稳位姿漂出容差时回退到容差内最近采样，不再隐式处理）。
7. **路点误差裕度与控制器妥协**：最大路点位置误差本次
   `0.1034 m`，距 0.15 m 容差裕度
   `0.0466 m`；额外 yaw=90° 测试的朝向误差
   `0.101562 rad` 距 0.15 rad 裕度约 `0.0484 rad`。这是把 controller
   `xy_goal_tolerance / yaw_goal_tolerance` 从 0.15 收紧到 0.10（验收记录口径
   仍为 0.15）、`WaitAtWaypoint` 暂停加到 800 ms 以取得停稳位姿采样，
   并给 early-stop 增加更严停靠阈值后的结果。控制器已相对上游降速
   （线速度 ±2.5→±0.8 m/s、`min_approach_linear_velocity` 0.5→0.2、
   `approach_velocity_scaling_dist` 1.0→1.5）；试跑把
   `min_approach_linear_velocity` 再降到 0.12 会导致第 3 个路点 60 s 超时，
   故保持 0.2，不以成功率换裕度。路线只覆盖起点附近空旷区，未测狭窄
   通道、绕障与动态障碍。
8. **验收范围**：`verify_results.py` 验的是已保存记录的字段、误差重算、
   TF 边集合、manifest 哈希与 run_id 一致性，不会重新启动仿真；
   “现场复现”由 `run_all.sh` 统一重跑保证。纯逻辑（TF 过滤、超时口径、
   误差重算、URDF 裁剪、参数生成）有 16 项单元测试；ROS 节点内部逻辑与
   异常恢复（定位丢失、Docker 重启、Gazebo 卡死）仍靠脚本轮询/重试/重跑，
   不是强保证。
9. **启动/复跑稳定性**：
   - `nav_task.py` 发送目标遇 action server 刚激活短暂拒收时，间隔 1.5 s
     重试最多 15 次；
   - 发送首个目标前等待 `map -> base_footprint` 稳定 1.5 s，避免重定位
     未收敛就下发目标；
   - 每项任务重建仿真/导航容器（而非仅重启），保证 `TF_SOURCE_PRUNE` 与
     参数文件切换真实生效；仿真时钟偶发不推进时 `start_sim_container.sh`
     会重建容器重试一次（本次统一复跑实际触发了一次）；
     `reset_sim.sh` 保留作手动重置
     （`docker stop -> 2 s 等待 -> start`，避免旧 Ignition transport 状态）；
   - `run_task*.sh` 容器内 `set -e`，脚本失败立即非零退出；结果带
     run_id/manifest 哈希，旧文件顶替会被验收查出。
