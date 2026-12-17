# SCAN-Planner 全向哨兵实车导航

ROS 2 Humble 工作区。默认使用 Super-LIO 输入和外部全局规划器下发的 Mode 3 路线。
闭环控制器直接发布 `/cmd_vel`。本仓库不启动定位、全局规划器或 UART。

## 1. 启动流程

入口为 [sentry_scan.launch.py](src/sentry_scan_adapter_cpp/launch/sentry_scan.launch.py)。
以下 4 个节点在 `/sentry_scan` 命名空间运行。表中相对话题名均相对于该命名空间。

| 节点 | 输入 | 输出 |
|---|---|---|
| `rm_input_adapter` | Super-LIO 位姿、速度、雷达位姿和点云 | `body_pose`、`sensor_pose`、`cloud`、健康状态和 `planning/reset` |
| `task_adapter` | `task/goal_in`、`task/goal_3d_in`、`task/path_in` | 规划系中的 `goal`、`goal_3d`、`initial_path` |
| `scan_planner_node` | 里程计、点云、当前模式的任务和控制器反馈 | `planning/bspline`、`planning/task_active`、`planning/heartbeat`、`task/recovery_status` |
| `closed_loop_controller` | B 样条、授权、心跳和实测运动状态 | 机体系 `/cmd_vel` 和 `planning/execution_status` |

默认同时启动 RViz。设置 `start_rviz:=false` 可关闭显示。仅在 Mode 3 指定
`reference_path_file` 时才启动 C++ 示例路线发布器，使用该选项时应停用外部路径源。
实车任务以消息的 `header.frame_id` 为准，map 系任务需提供 map 到 odom 的 TF。

**rebuild 第一阶段** 新增 [实车验收清单](REBUILD_STAGE1.md)。
内部 `Bspline` 增加授权编号、参考版本和段终点信息，规划器与跟踪器须一起编译、部署和重启。
全局端仍按 2 Hz 发送完整路径。`ReferencePath` 和 `RecoveryStatus` 新增 `uint64 mission_id`，
全局规划器和 SCAN 必须使用同一版 `scan_planner_msgs` 重新编译、部署和重启。

控制器通过 `planning/execution_status` 反馈执行状态。最终段实际 XY 误差小于
0.15 m 且实测平移速度小于 0.1 m/s 时报告到达，FSM 复核实测状态并撤权。
局部段到期仍未到达时，控制器停止执行过期轨迹，FSM 从里程计重新规划。
Mode 2 只按实测位置推进中间航点。Mode 3 全局端仍负责判断任务完成和停止发布路线。

---

## 2. 文件与参数

| 需要调整的内容 | 文件 |
|---|---|
| 启动参数、话题重映射、控制限速同步 | [sentry_scan.launch.py](src/sentry_scan_adapter_cpp/launch/sentry_scan.launch.py) |
| 输入外参、输入有效性、任务话题 | [sentry_adapter.yaml](src/sentry_scan_adapter_cpp/config/sentry_adapter.yaml) |
| FSM、地图、运动约束、优化权重 | [sentry_planner.yaml](src/planner/plan_manage/config/sentry_planner.yaml) |
| 闭环控制器、轴限速、超时 | [sentry_controllers.yaml](src/planner/plan_manage/config/sentry_controllers.yaml) |
| 显示和目标工具 | [sentry_scan.rviz](src/sentry_scan_adapter_cpp/rviz/sentry_scan.rviz) |
| Mode 2 航点、Mode 3 示例路线 | [waypoints.example.yaml](src/planner/plan_manage/config/waypoints.example.yaml)、[reference_path.example.yaml](src/planner/plan_manage/config/reference_path.example.yaml) |

`src/sentry_scan_adapter_cpp/src` 对接实车和任务输入。`src/planner/plan_manage/src`
提供 FSM、规划管理器和闭环控制器。栅格地图、A*、B 样条优化、轨迹工具和消息定义分别在
`plan_env`、`path_searching`、`bspline_opt`、`traj_utils` 和 `scan_planner_msgs`。

## 3. 构建与启动

### 构建
```bash
cd ~/scan_VI_26_Sentry
./build.sh                       # colcon build --symlink-install（Release）
source install/setup.bash        # 每个新终端都要 source
```

升级旧工作区时更新外部启动脚本，使用下方入口。规划器和控制器 YAML 的顶层节点名统一为
`/sentry_scan/scan_planner_node` 和 `/sentry_scan/closed_loop_controller`。
若车上另存了标定值或控制参数，迁移时保留这些值，并使用新节点名。

### 启动（直连实车）
```bash
# 先按 VI_27_Navigation 的方式启动 Super-LIO、TfTransformer、uart_node
# 然后：
ros2 launch sentry_scan_adapter_cpp sentry_scan.launch.py start_rviz:=true
# 启动后：跟踪器直接向 /cmd_vel 输出速度 → uart_node → 电控
```
常用参数（`ros2 launch sentry_scan_adapter_cpp sentry_scan.launch.py --show-args` 看全部）：

| 参数 | 默认 | 说明 |
|---|---|---|
| `start_rviz` | true | 是否同时启动 RViz |
| `planning_frame` | odom | 规划系（现场已确认用 odom） |
| `odom_topic` | `/lio/robo_odom/imu_fre` | 机器人中心 pose（base_footprint）；上游未填 twist |
| `velocity_topic` | `/lio/odom/imu_fre` | IMU 点速度；适配器转换角速度并补偿杆臂 |
| `cloud_topic` | `/lio/cloud_world` | odom 系世界点云 |
| `sensor_pose_topic` | `/lio/odom/lidar_fre` | 与云同 stamp 的 IMU pose；留空时使用雷达 TF |
| `robot_height` / `robot_radius` | 0.20 / 0.26 | 车高和半径，单位 m |
| `body_height` / `inflation_z_up` / `inflation_z_down` | 0.16 / 0.05 / 0.0 | 参考中心高度和上下膨胀距离，单位 m |
| `safety_margin` | 0.0 | 额外余量 |
| `navi_mode` | 3 | 1=目标、2=参数航点、3=参考路线 |
| `controller_cmdvel_topic` | `/cmd_vel` | 跟踪器输出去向（默认直连底盘） |
| `keypoints_file` | 空 | Mode 2 必填，规划系机体参考中心坐标 |
| `reference_path_file` | 空 | Mode 3 可选，地面坐标，默认使用外部路线 |

Mode 2 可使用 `ros2 run scan_planner keypoint_recorder.py` 记录实际航点。录点工具默认订阅
`/sentry_scan/body_pose`，可用 `--odom` 指定其他里程计话题。启动时传入
`navi_mode:=2 keypoints_file:=绝对路径`。示例文件仅用于说明参数格式，
使用前应按场地和坐标系替换坐标。

### Mode 3 全局任务编号

Mode 3 接入全局规划时，保持默认模式并省略
`reference_path_file`。全局规划器向 `/sentry_scan/task/path_in` 周期发布
`scan_planner_msgs/msg/ReferencePath`；内部 `/sentry_scan/initial_path` 也使用此类型。
这是消息类型变更，旧的 `nav_msgs/msg/Path` 发布方需要更新。上游 `/lio/path` 是已行驶轨迹，
不是任务路径。NORMAL 仍按原逻辑更新全局参考并触发局部重规划，包括内容相同的 2 Hz 更新；
SCAN 未增加任何内部定时全局重规划，也未改变 `fsm.max_replan_fail_count` 默认值 1000。

消息定义如下，`path` 内仍填写地面 z，SCAN 加一次 `body_height`：

```text
# scan_planner_msgs/msg/ReferencePath
uint8 NORMAL=0
uint8 RECOVERY=1
uint8 type
uint64 mission_id
uint64 recovery_id
nav_msgs/Path path
```

**全局端为每次导航分配一个非零且严格递增的 `mission_id`。** 同一任务每 0.5 s
发布从当前车位到真实终点的完整路径，重规划、改道和恢复期间均沿用原编号。
每次更新都要刷新 `path.header.stamp`，按源时间递增。SCAN 丢弃零编号、旧编号、
已到达或已取消的编号，以及重复或乱序的 NORMAL 时间戳。
全局端单独重启时请延续编号，例如持久化计数器。SCAN 进程内保存最近编号，
重启 SCAN 前应先停止旧任务发布。

新任务即使终点相同也要用更大的编号。通过输入检查后，SCAN 先撤销旧授权，
等新任务局部规划成功再授权。同一任务内，更新参考路径不撤权，`reference_version`
仍由 SCAN 维护。局部 `task_id` 只标识执行授权，急停恢复后可能变化。
锁存期间若要换任务，先停发旧路径并 reset，等收到 CANCELLED 后再发新任务。

| 输入 | `type` / `recovery_id` | 行为 |
|---|---|---|
| 普通 2 Hz 更新 | NORMAL / 0 | 更新参考并重规划，跟踪偏差超限时从实际位置和速度起步 |
| 恢复候选 | RECOVERY / 本次失败编号 | 仅锁存停车期间、mission_id 和 recovery_id 都匹配时接受，规划验证成功后才恢复授权 |
| 锁存期间的 NORMAL、旧编号或重复 RECOVERY | — | 不解除锁存，不发布运动轨迹 |

普通临时急停仍可由本地恢复；临时急停期间的 NORMAL 可以更新参考，但不能直接授权执行。
只有连续局部规划失败达到原有上限，才撤销授权、锁存停车，并发布一次
`/sentry_scan/task/recovery_status`（`scan_planner_msgs/msg/RecoveryStatus`）。
锁存保存在状态机之外，当前实现留在 EMERGENCY_STOP，不会经 WAIT_TARGET 被普通更新重新启动。
该状态话题使用 reliable、transient_local、depth=1；全局订阅方应使用相同 QoS。

| `RecoveryStatus.state` | 含义 | 全局端处理 |
|---|---|---|
| REQUIRED=1 | 局部失败达到上限，需要本次恢复 | 保存 `recovery_id`，针对本次失败重新计算候选，以 RECOVERY / 相同编号发布 |
| RESUMED=2 | SCAN 已验证局部轨迹并恢复授权 | 同一任务切回 NORMAL / 0，后续更新必须沿用恢复后的路线 |
| CANCELLED=3 | 等待恢复期间任务被 reset 取消 | 丢弃该恢复请求，停止该任务的路线发布 |

状态消息的 `mission_id` 回传当前全局任务编号，处理状态前应核对编号。
`header.frame_id` 是规划系（实车默认 odom），`current_body_pose` 是实际车体位姿，
`goal_ground` 是最近接受的未截短路线终点的地面坐标，`body_height` 是参考点高度，
`reason` 说明事件原因。若全局在 map 中规划，应按状态时间戳转换坐标。
恢复编号在每次失败时更新，reset 后不复用，节点启动使用系统时钟初始化序列。
上限事件不严格等同于物理卡死，数值可行性失败也可能触发，应结合日志诊断。

RECOVERY 先在 task_adapter 中按 `path` 的时间戳转换坐标，保留类型和编号。
SCAN 保持锁存，等到里程计新鲜、反馈速度小于 0.1 m/s 后，从实际位置和速度规划局部轨迹。
只有生成成功并通过现有局部规划检查后才发布新轨迹、恢复执行授权，随后反馈 RESUMED。
失败候选不发布任何 B 样条，保持原编号等待下一条候选；每条候选最多验证一次，
由全局的发布节奏提供新候选，不在本地加入定时恢复重试。
`fsm.recovery_path_max_age` 默认 1.0 s，`fsm.recovery_odom_timeout` 默认 0.5 s；
候选在等车停稳期间过期后需要重新发布。Path 和各 PoseStamped 请使用有效的新时间戳。
恢复后的旧 RECOVERY 不再触发任务；恢复提交之前排队的 NORMAL 也不会覆盖新路线。

全局发布方示例（由现有全局算法生成 `candidate_path`）：

```python
from scan_planner_msgs.msg import ReferencePath, RecoveryStatus
from rclpy.qos import QoSProfile, DurabilityPolicy

path_pub = node.create_publisher(ReferencePath, '/sentry_scan/task/path_in', 1)
status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
# 只处理 mission_id 与当前任务匹配的 /sentry_scan/task/recovery_status。
# REQUIRED: 针对本次失败计算候选，使用 RECOVERY 和收到的 recovery_id。
# RESUMED: 切回 NORMAL；CANCELLED: 停止当前任务。
message = ReferencePath()
message.mission_id = active_mission_id  # 接收新导航任务时分配一次，2 Hz 刷新时保持不变
message.type = ReferencePath.RECOVERY if recovering else ReferencePath.NORMAL
message.recovery_id = pending_recovery_id if recovering else 0
message.path = candidate_path  # 本帧全局规划结果，包含有效时间戳与坐标系
path_pub.publish(message)
```

全局端应在确实处理本次失败并重新计算后标记 RECOVERY；仅把旧 Path 改标签不能代替重规划。
本仓库实现 SCAN 接收端、状态反馈和示例路线发布器；外部全局节点需要依赖
`scan_planner_msgs` 并按以上协议接入。示例路线发布器只发布 NORMAL，不会自行解除锁存。
构建时选择 `scan_planner_msgs scan_planner sentry_scan_adapter_cpp`，全局端也须加载同一接口工作空间。

实车排查坡顶障碍与短距离换目标时，应区分以下数据：

- `/goal_point` 白球显示收到的地面航点加 `body_height`；最后一球还可能被占据终点回退逻辑调整。
  当前参考重建后会先删除上一批白球，避免航点数减少时残留旧编号。白球不是 B 样条控制点。
- rebound/refine 的 z 梯度已锁定，A* 在 XY 中扩展、按起终点插值高度；随机中点只允许 XY 横向扰动。
  固定 z 不等于验证地面支撑，原始 Path 的高度、全局多项式高度和实际坡面仍需对应。
- `inflation_z_up/down` 决定障碍点沿 z 的膨胀范围，并不会因为 `robot_height` 非零就自动覆盖整车高度。
  实车 launch 显式指定的薄 z 范围需要结合地面点处理和车体尺寸核对，不能据此假设机器人可越过障碍。
- 短距离 rest-to-rest 初始化使用 `T=2*sqrt(d/a)`，长距离使用 `(d-v*v/a)/v+2*v/a`，在 `d=v*v/a` 处连续。
  优化后按合速度、合加速度和加加速度上限调整节点间隔。
- 启动文件取 `manager.max_vel`、`max_vx`、`max_vy` 的最小值作为规划器和控制器的合速度上限，
  并将 `manager.max_acc` 同步到控制器。参数在启动时生效。

需要保留坡顶复现数据时，可短时记录输入路线、实际位姿、执行轨迹、膨胀层与日志：

```bash
ros2 bag record -o slope_debug /sentry_scan/task/path_in /sentry_scan/body_pose \
  /sentry_scan/planning/bspline /sentry_scan/goal_point \
  /sentry_scan/grid_map/occupancy_inflate /sentry_scan/task/recovery_status /cmd_vel /rosout
```

Mode 3 同一任务每次刷新都从衔接状态重新生成初值。旧轨迹仍有效且跟踪误差在限值内时，
衔接点的位置、速度、加速度取自旧轨迹当前时刻。仅位置超限时保留速度和加速度，
速度超限时限制与实测速度的差值并按比例衰减加速度。旧段过期或未在跟踪时使用实测位置、实测速度和零加速度。
新初值不拼接旧轨迹的未来段，碰撞重规划也遵循这一规则。

| 参数 | 实车默认值 | 作用 |
|---|---|---|
| `manager.reference_path_tracking` | `false` | false 使用多项式初值，true 沿全局参考段采样初始化 |
| `optimization.lambda_reference_path` | `0.1` | 两种初值均可使用的 XY 贴合权重，设为 0.0 关闭该代价 |

使用多项式初值时，正常前视取自原始三维折线。贴合代价使用实车投影点到局部目标之间的
有序折线，保留中间转角。若目标因占据而调整，改用调整后的全局参考段。沿参考初始化时
仍使用插值后的全局参考段及相应的高度处理。贴合代价按弧长采样，比较样条节点与对应参考点的
XY 位置，允许绕障时偏离。碰撞检查和运动约束继续生效。时间分配统一拉伸节点间隔。

实车 `sentry_scan.launch.py` 的 `reference_path_tracking` 默认留空，跟随 YAML。
显式设置 `reference_path_tracking:=true/false` 只覆盖初始化选项，贴合权重仍从 YAML 读取。
旧配置若同时设有 `false` 和非零权重，升级后该权重会生效。要完全关闭参考初始化与贴合代价，
请同时设置 `false` 和 `0.0`。两项参数均在启动时缓存，修改后重启节点，并核对启动日志。

局部初始化在旧轨迹过期时回退到多项式，拒绝非有限或退化采样，并限制采样尝试次数及
初始点数（最多 512），避免空轨迹尾部越界、无限重采样或后续稠密矩阵分配失控。
规划状态机发布 `planning/heartbeat`；实车跟踪器配置 `require_planner_heartbeat: true`、
`planner_heartbeat_timeout: 0.5`。规划回调卡住或进程退出、心跳超时时，即使里程计仍正常，
跟踪器也会输出零速度并遗忘旧轨迹。心跳恢复后仍需新轨迹才会继续运动。

标定参数在 `src/sentry_scan_adapter_cpp/config/sentry_adapter.yaml`：
`sensor_pose_offset_xyz` / `sensor_pose_rotation_xyzw` 来自 Super-LIO 的
`lio.extrinsic.lidar_imu`；`imu_to_body_offset_xyz` 按其源码公式
`-R_odom_robo * t_odom_robo` 取自 `lio.extrinsic.odom_robo`。默认值对齐上游
`super_lio/config/livox_360.yaml`。上游更新标定时须同步这些参数。

### 台架和落地前的检查
```bash
# 单一速度源：应只有 /sentry_scan/closed_loop_controller 一个发布者
ros2 topic info -v /cmd_vel
# 停车手段：Ctrl-C 停止启动进程即停止发布；电控侧是否自动归零取决于 MCU 看门狗（见第 6 节实测）
```

---

## 4. RViz 说明

固定坐标系 = `odom`。已配置的关键显示：
- **Super-LIO cloud (/lio/cloud_world)**：上游世界系点云
- **Sensor Cloud**：适配后进入 SCAN 的云（白色）
- **Occupancy**：体素占据（青色方块，0.05 m）
- **Inflated Occupancy**：膨胀包络（橙色半透明，0.06 m）
- **SCAN path (optimal_list Marker)**：规划出的轨迹
- **Sentry envelope + heading**：碰撞包络与机头方向
- **RM odom**：真实机体位姿（箭头）
- 2D Goal Pose 已指向 `/sentry_scan/task/goal_in`（**不会**触发 Nav2）

### Mode 1：RViz 目标与终端三维目标

在启动命令后添加 `navi_mode:=1` 即可同时使用两个入口，无需切换参数：

| 输入 | 话题（`geometry_msgs/msg/PoseStamped`） | 目标高度 |
|---|---|---|
| RViz 2D Goal Pose | `/sentry_scan/task/goal_in` | 沿用初始 `body_pose.z`，保留原有行为 |
| 终端三维目标 | `/sentry_scan/task/goal_3d_in` | 使用坐标转换后的完整 xyz，z 为机体参考中心的坐标 |

两个入口都先经过 `task_adapter` 的时间戳检查与 TF 转换，随后分别送到
`/sentry_scan/goal` 和 `/sentry_scan/goal_3d`。请在收到初始 `body_pose` 后发布；
每次有效目标会更新当前任务，两个入口可以交替使用。

例如发送 `odom` 系下 `(2.0, 1.0, 0.8)`，单位为米：

```bash
source ~/scan_VI_26_Sentry/install/setup.bash
ros2 topic pub --once /sentry_scan/task/goal_3d_in geometry_msgs/msg/PoseStamped \
  "{header: {stamp: now, frame_id: odom},
    pose: {position: {x: 2.0, y: 1.0, z: 0.8}, orientation: {w: 1.0}}}"
```

`stamp: now` 必须保留；空坐标系、无 TF 的坐标系、过期时间戳及非有限坐标会被拒绝。
若启动时修改了 `planning_frame`，请使用对应坐标系的坐标与 `frame_id`，
也可以填写有有效 TF 的其他坐标系。三维入口允许负 z，但仍受地图边界和碰撞检查约束；
目标被占据时，规划器可能回退到全局轨迹上的可行点，并打印 `Target ... is occupied`。

可在 RViz 查看目标 Marker，或在另一个终端查看最终目标坐标：

```bash
ros2 topic echo /sentry_scan/goal_point --field pose.position
```

三维目标用于指定规划终点；当前实车跟踪器只输出平面速度与朝向控制，无法主动控制升降。
本入口不加载地面网格；其他入口若加载地形网格，三维目标不会被 FSM 改高，
但局部规划仍受其地形跟随规则约束。

---

## 5. 当前上游接口（按 VI_27_Navigation 源码，运行频率待实测）

| 项 | 值 |
|---|---|
| 输入话题 | `/lio/robo_odom/imu_fre`、`/lio/odom/imu_fre`、`/lio/odom/lidar_fre`、`/lio/cloud_world` |
| TF | TfTransformer 发布 `odom→base_footprint`；当前源码未发布 IMU/雷达 TF，因此射线原点使用同帧 LIO pose 加外参 |
| 规划系 | `odom`，对齐 Super-LIO 的 `lio.output.world_frame_id` |
| 碰撞包络 | 默认圆柱半径 0.26 m，垂直膨胀范围由启动参数单独指定 |
| 速度语义 | `/lio/odom/imu_fre` 的 linear 在 odom，angular 在 IMU；适配器统一到规划系并用 `v_body=v_imu+ω×r` 补偿参考点 |
| 底盘入口 | `/cmd_vel`（`uart_node` 与 `TfTransformer` 订阅，`geometry_msgs/Twist`，RELIABLE/VOLATILE） |
| 旋转语义 | RM `uart_node` 把 `linear.z` 当 yaw（仅特殊区域/SCAN 接管分支），`angular.z` 不被使用 |
| 电控接管前置 | `uart_node` 的 `control_id=25` 只在 `is_in_special_area` 或 `enable_scan_control_` 成立时下发；否则电控可能忽略速度——**开车前必须确认该条件成立** |

---

## 6. 安全与停车条件

- 当前 launch 默认向 `/cmd_vel` 输出。离线测试时设置独立的 ROS 域和 `controller_cmdvel_topic:=/sentry_scan/test_cmd_vel`，在启动日志中核对输出话题。
- 闭环跟踪器执行速度限幅，里程计超时以及实车配置下的规划器心跳超时会归零并清除旧轨迹；
  实车需要单一速度源检查、现场急停和 MCU 看门狗。
- 接管前必须现场实测（不可引用仿真值）：
  1. 急停方式的停车时间；
  2. **MCU 在速度停发后多久归零**；
  3. 启动进程被杀/崩溃时的停车表现；
  4. 取消（`planning/reset`）后的停车时限；
  5. `health_ok=false` 或地图停更后的停车时限。
- 首轮只做**平坦空旷区域**低速（建议 ≤0.2 m/s），不测洞口/坡道/小陀螺。

---

## 7. 已知限制

- Super-LIO 外参须与适配器配置一致；本轮验证使用合成输入，尚未验证新上游在实车上的频率、时钟和控制效果。
- 旋转当前不透传（跟踪器 `yaw_candidate_enabled=false`；RM 的 yaw 走 `linear.z`）。
- 规划出路径 ≠ 车辆能安全通过；包络/几何参考点已目视确认，但未做标定级验证。
