# scan_VI_26_Sentry —— SCAN-Planner 实车适配精简版

这是从迁移工作区 `adapt_VI_26_Sentry` 抽出的**可部署最小集合**：只保留 SCAN-Planner 核心、
RM→SCAN 实车适配层、RViz 配置与启动入口。**不含**仿真包（Gazebo/mockamap/开环预览）、
文档、实验脚本与历史结果。

- 运行链实现语言：**全 C++**（SCAN 本体、输入/任务适配器、闭环跟踪器）
- 构建系统：ROS 2 Humble + colcon（ament_cmake）
- 当前默认对接 `~/VI_27_Navigation` 的 **Super-LIO**；跟踪器默认向 `/cmd_vel` 输出速度。

---

## 1. 架构与数据流

```
  实车 (RM)                              SCAN-Planner (本仓库)                      输出
  ─────────                              ────────────────────                       ────
  /lio/robo_odom/imu_fre ─┐
  /lio/odom/imu_fre      ─┤
  /lio/odom/lidar_fre    ─┼─> rm_input_adapter ─> body_pose / sensor_pose / cloud ─┐
  /lio/cloud_world      ─┘        │                                             │
                                  └─> health_ok / health / planning/reset        │
  TF: map→odom（用于 map 任务）；射线原点使用点云同帧 LIO 位姿与雷达外参             │
                                                                                 v
  RViz 2D Goal Pose ─> task/goal_in ─> task_adapter ─> goal ──┐            scan_planner_node
  参考路线     ─> task/path_in ─> task_adapter ─> initial_path ┤            （FSM 三模式）
                                                              ├──> grid_map ──> A*/B样条优化
                                                              │
                                                              v
                                                    closed_loop_controller
                                                    （全向跟踪器）
                                                              │ cmd_vel
                                                              v
                                                              │
                                                              v
                                        /cmd_vel（跟踪器直连）──> uart_node ──> 电控
```

**本副本是"直连实车"版本**：`closed_loop_controller` 直接发布 `/cmd_vel` → `uart_node` → 电控。
已按用户要求**移除**影子门控（`shadow_guard`）、命令闸门（`cmd_gate`）与断流闸门（`input_pause_gate`）
及其限幅/默认拒发/锁止逻辑。**没有任何软件层阻拦速度输出**，接管前请自行确认单一速度源与急停。

保留的是 SCAN 原生机制（不属于我们加的安全层）：任务授权 `planning/task_active`、
输入健康 `health_ok` 与 `planning/reset`（输入失效时撤销任务），它们不影响正常开车。

**rebuild 第一阶段** 新增 [实车验收清单](REBUILD_STAGE1.md)。
内部 `Bspline` 增加授权编号、参考版本和段终点信息，规划器与跟踪器须一起编译、部署和重启。
全局端仍按 2 Hz 发送完整路径。`ReferencePath` 和 `RecoveryStatus` 新增 `uint64 mission_id`，
全局规划器和 SCAN 必须使用同一版 `scan_planner_msgs` 重新编译、部署和重启。

控制器通过 `planning/execution_status` 反馈执行状态。最终段实际 XY 误差小于
0.15 m 且实测平移速度小于 0.1 m/s 时报告到达，FSM 复核实测状态并撤权。
局部段到期仍未到达时，控制器停止执行过期轨迹，FSM 从里程计重新规划。
Mode 2 只按实测位置推进中间航点。Mode 3 全局端仍负责判断任务完成和停止发布路线。

---

## 2. 目录与文件作用

```
src/planner/                    ← SCAN-Planner 核心（上游 SCAN-Planner-Ros2 的实现副本）
├── scan_planner_msgs/          自定义消息
│   └── msg/{Bspline,DataDisp,TaskAuthorization,ExecutionStatus,ReferencePath,RecoveryStatus}.msg
│        Bspline：跟踪器接收的轨迹；DataDisp：可视化数据；TaskAuthorization：任务授权(task_id)
├── plan_env/                   栅格地图与射线
│   ├── src/grid_map.cpp        占据栅格：点云融合、无效云拒绝、严格传感器配对、
│   │                           膨胀包络（圆柱半径/高度）、发布 grid_map/{occupancy,occupancy_inflate,
│   │                           unknown,cloud_update}；cloud_update 是"地图真的在更新"的心跳
│   └── src/raycast.cpp         射线投射（自由空间/障碍标记）
├── path_searching/
│   └── src/dyn_a_star.cpp      动力学 A*（前端搜索，考虑加速度/速度上限）
├── bspline_opt/                后端轨迹优化
│   ├── src/uniform_bspline.cpp        B 样条表示（位置/速度/加速度求值）
│   ├── src/bspline_optimizer.cpp      代价函数与梯度优化（平滑/避障/可行性）
│   └── src/gradient_descent_optimizer.cpp  优化器实现
├── traj_utils/
│   ├── src/planning_visualization.cpp 可视化发布（optimal_list/goal_point/global_list 等 Marker）
│   └── src/polynomial_traj.cpp        多项式轨迹工具
└── plan_manage/                状态机与执行
    ├── src/scan_replan_fsm.cpp        三模式状态机：
    │                                  Mode 1 = 单目标(rviz goal)、Mode 2 = 参数航点、Mode 3 = 参考路线；
    │                                  负责重规划、取消/复位、发布 TaskAuthorization
    ├── src/planner_manager.cpp        规划管理器（A* → B 样条 → 可行性检查 → 输出轨迹）
    ├── src/scan_planner_node.cpp      节点入口（参数、话题接线）
    ├── src/closed_loop_controller.cpp 全向闭环跟踪器：接收 Bspline → 发布 cmd_vel（默认话题名 cmd_vel）
    ├── src/go2_gait_publisher.cpp     四足步态发布（本实车不使用）
    ├── src/go2_kinematic_sim.cpp      四足运动学仿真（**不用于实车**）
    ├── src/open_loop_controller.cpp   开环里程计模拟（**不用于实车**，会发布假 odom）
    ├── launch/                        上游 launch（仿真用；实车请用下节的适配层 launch）
    ├── config/                        SCAN 参数（栅格分辨率、膨胀、速度/加速度上限、规划权重…）
    └── scripts/reference_path_publisher.py  上游 Python 参考路线发布器（本仓库改用 C++ 版本）

src/sentry_scan_adapter_cpp/    ← 实车适配层（本仓库新增，全 C++）
├── src/rm_input_adapter_node.cpp        实车输入→SCAN：
│          （真实 TfTransformer 先发 odom、后广播同 stamp 的 TF，按消息时刻查会被误拒）
│          （xyz 字段/FLOAT32/count/offset/大端/row_step/data 长度），再做刚体变换
├── src/task_adapter_node.cpp            目标与路线坐标转换：任意 frame → 规划系（未知/空 frame 拒绝）
├── src/reference_path_publisher_node.cpp Mode 3 参考路线发布（参数 waypoints，等 body_pose 后周期发布）
├── （本副本已移除）shadow_guard / cmd_gate / input_pause_gate 三个安全节点
├── launch/sentry_scan_shadow.launch.py  实车启动入口（见第 3 节）
├── launch/sentry_scan_shadow.rviz       RViz 配置（真实云/适配云/体素占据/膨胀/包络/轨迹/目标）
├── config/shadow_contract.yaml          适配层与门控的参数模板
├── config/shadow_test_waypoints.yaml    Mode 2 测试航点
├── config/shadow_test_reference_path.yaml Mode 3 测试路线
└── test/test_cloud_layout_logic.cpp     点云布局反例单测（缺字段/错类型/截断/大端等）
```

---

## 3. 构建与启动

### 构建
```bash
cd ~/scan_VI_26_Sentry
./build.sh                       # colcon build --symlink-install（Release）
source install/setup.bash        # 每个新终端都要 source
```

### 启动（直连实车）
```bash
# 先按 VI_27_Navigation 的方式启动 Super-LIO、TfTransformer、uart_node
# 然后：
ros2 launch sentry_scan_adapter_cpp sentry_scan_shadow.launch.py start_rviz:=true
# 启动后：跟踪器直接向 /cmd_vel 输出速度 → uart_node → 电控
```
常用参数（`ros2 launch sentry_scan_adapter_cpp sentry_scan_shadow.launch.py --show-args` 看全部）：

| 参数 | 默认 | 说明 |
|---|---|---|
| `start_rviz` | false | 是否同时启动 RViz（现场建议 true） |
| `planning_frame` | odom | 规划系（现场已确认用 odom） |
| `odom_topic` | `/lio/robo_odom/imu_fre` | 机器人中心 pose（base_footprint）；上游未填 twist |
| `velocity_topic` | `/lio/odom/imu_fre` | IMU 点速度；适配器转换角速度并补偿杆臂 |
| `cloud_topic` | `/lio/cloud_world` | odom 系世界点云 |
| `sensor_pose_topic` | `/lio/odom/lidar_fre` | 与云同 stamp 的 IMU pose；留空时使用雷达 TF |
| `robot_height` / `robot_radius` | 0.15 / 0.26 | 碰撞包络（现场实测确认的圆柱尺寸） |
| `safety_margin` | 0.0 | 额外余量 |
| `navi_mode` | 1 | 1=目标、2=参数航点、3=参考路线 |
| `controller_cmdvel_topic` | `/cmd_vel` | 跟踪器输出去向（本副本默认直连底盘） |
| `shadow_guard` / `cmd_gate` / `input_gate` | 无 | 本副本已移除这些安全节点 |

### Mode 3 全局任务编号

Mode 3 接入全局规划时，沿用原有底盘输出等参数，增加 `navi_mode:=3`，省略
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
  日志中的 `Need to reallocate time` 只是进入重分配；后续是否出现动态可行性/碰撞失败才决定能否发布。
- 跟踪器限到 `max_vx=max_vy=0.5` 时，实车应把 `manager.max_vel`、`optimization.max_vel` 同步到 0.5。
  这些参数在启动时读取；只降低输出限速不会改变轨迹的时间进度。

需要保留坡顶复现数据时，可短时记录输入路线、实际位姿、执行轨迹、膨胀层与日志：

```bash
ros2 bag record -o slope_debug /sentry_scan/task/path_in /sentry_scan/body_pose \
  /sentry_scan/planning/bspline /sentry_scan/goal_point \
  /sentry_scan/grid_map/occupancy_inflate /sentry_scan/task/recovery_status /cmd_vel /rosout
```

实车配置 `sentry_planner.yaml` 默认关闭 `manager.reference_path_tracking`。
同任务刷新时，旧轨迹仍有效且实车跟踪误差在限值内，SCAN 继承瞬时位置、速度和加速度，
并尝试取旧轨迹前方一个采样间隔处的状态，连接最新局部目标，作为重新优化的初值。
可用轨迹不足、拼接点未靠近新目标或离新目标过近时，回退到多项式初始化。
碰撞触发的重规划跳过前段复用。超出跟踪误差限值则从实测位置和速度起步。

开启贴合时，Mode 3 沿当前青色全局参考段采样初始化，并在初次优化中加入参考贴合
软约束；时间细化阶段保持已经避障成功的局部形状，避免重新拉回障碍物中。
这样减少无障碍时红黄局部轨迹切弯、绕大弧的问题。参考段保持原有
顺序和 Z 高度形状；主要优化仍调整 XY，碰撞检查与运动约束继续生效，遇障允许偏离。
实车 `sentry_scan_shadow.launch.py` 的 `reference_path_tracking` 默认留空，跟随 YAML 中的
`manager.reference_path_tracking`。显式传 `reference_path_tracking:=true/false` 时才覆盖 YAML；
false 同时关闭参考段初始化与贴合代价。启动日志打印 YAML 路径、
开关来源，以及 C++ 实际读取的开关值。修改配置后需重启 launch，重新编译不会改变正在运行的节点。
可用 `ros2 param get /sentry_scan/scan_planner_node manager.reference_path_tracking` 检查参数，
并以本次启动日志为准：当前开关在启动时缓存，不支持运行中通过 `ros2 param set` 切换。
`optimization.lambda_reference_path` 是独立的贴合权重，越大越倾向于
贴合参考，0 仅关闭该代价（仍沿参考初始化）。时间分配统一拉伸节点间隔，不再使用旧的二次拟合代价 `lambda_fitness`。
这些参数在启动时读取，修改后需重启节点；贴合是软约束，不保证逐个精确经过航点。

局部初始化在旧轨迹过期时回退到多项式，拒绝非有限或退化采样，并限制采样尝试次数及
初始点数（最多 512），避免空轨迹尾部越界、无限重采样或后续稠密矩阵分配失控。
规划状态机发布 `planning/heartbeat`；实车跟踪器配置 `require_planner_heartbeat: true`、
`planner_heartbeat_timeout: 0.5`。规划回调卡住或进程退出、心跳超时时，即使里程计仍正常，
跟踪器也会输出零速度并遗忘旧轨迹。心跳恢复后仍需新轨迹才会继续运动。

标定参数在 `src/sentry_scan_adapter_cpp/config/shadow_contract.yaml`：
`sensor_pose_offset_xyz` / `sensor_pose_rotation_xyzw` 来自 Super-LIO 的
`lio.extrinsic.lidar_imu`；`imu_to_body_offset_xyz` 按其源码公式
`-R_odom_robo * t_odom_robo` 取自 `lio.extrinsic.odom_robo`。默认值对齐上游
`super_lio/config/livox_360.yaml`。上游更新标定时须同步这些参数。

### 台架/落地前的检查（本副本无软件限幅，务必先做）
```bash
# 单一速度源：应只有 /sentry_scan/closed_loop_controller 一个发布者
ros2 topic info -v /cmd_vel
# 停车手段：Ctrl-C 影子入口即停止发布；电控侧是否自动归零取决于 MCU 看门狗（见第 6 节实测）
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

使用原来的启动命令，保持 `navi_mode:=1` 即可同时使用两个入口，无需切换参数：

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
| 碰撞包络 | 半径 0.26 m、高 0.15 m 的圆柱（已确认，**不得为通过而缩小**） |
| 速度语义 | `/lio/odom/imu_fre` 的 linear 在 odom，angular 在 IMU；适配器统一到规划系并用 `v_body=v_imu+ω×r` 补偿参考点 |
| 底盘入口 | `/cmd_vel`（`uart_node` 与 `TfTransformer` 订阅，`geometry_msgs/Twist`，RELIABLE/VOLATILE） |
| 旋转语义 | RM `uart_node` 把 `linear.z` 当 yaw（仅特殊区域/SCAN 接管分支），`angular.z` 不被使用 |
| 电控接管前置 | `uart_node` 的 `control_id=25` 只在 `is_in_special_area` 或 `enable_scan_control_` 成立时下发；否则电控可能忽略速度——**开车前必须确认该条件成立** |

---

## 6. 安全与停车条件

- 当前 launch 默认向 `/cmd_vel` 输出；启动日志会打印实际输出话题。需要只看候选速度时显式设置 `controller_cmdvel_topic:=cmd_vel_candidate`。
- 闭环跟踪器执行速度限幅，里程计超时以及实车配置下的规划器心跳超时会归零并清除旧轨迹；
  本副本没有独立的命令闸门，仍需要单一速度源检查、现场急停和 MCU 看门狗。
- 接管前必须现场实测（不可引用仿真值）：
  1. 急停方式的停车时间；
  2. **MCU 在速度停发后多久归零**；
  3. 影子入口进程被杀/崩溃时的停车表现；
  4. 取消（`planning/reset`）后的停车时限；
  5. `health_ok=false` 或地图停更后的停车时限。
- 首轮只做**平坦空旷区域**低速（建议 ≤0.2 m/s），不测洞口/坡道/小陀螺。

---

## 7. 已知限制

- Super-LIO 外参须与适配器配置一致；本轮验证使用合成输入，尚未验证新上游在实车上的频率、时钟和控制效果。
- 旋转当前不透传（跟踪器 `yaw_candidate_enabled=false`；RM 的 yaw 走 `linear.z`）。
- 规划出路径 ≠ 车辆能安全通过；包络/几何参考点已目视确认，但未做标定级验证。
- 本副本不含仿真包与历史文档；完整证据与决策记录在迁移工作区 `~/adapt_VI_26_Sentry`。
