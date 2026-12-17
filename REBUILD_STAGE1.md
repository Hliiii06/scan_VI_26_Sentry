# rebuild 第一阶段实车验收

本阶段从 `feature/adapt_27_Nav` 的 `b5c84f7` 开始。全局规划器继续以 2 Hz 发布
`ReferencePath`。相同内容的 NORMAL 仍会触发局部规划。恢复锁存仍沿用原协议，RECOVERY 需要同时匹配全局任务编号和恢复编号。全局端仍需在任务结束时停止发布，取消时先停发再 reset。

## 部署范围

`ReferencePath` 和 `RecoveryStatus` 均新增 `uint64 mission_id`。全局发布端也要重新编译，
每个导航任务分配一个非零、严格递增的编号，普通更新和恢复沿用同一编号。
全局端单独重启时也要延续编号。详见 [全局接入说明](README.md#mode-3-全局任务编号)。

`scan_planner_msgs/msg/Bspline` 新增 `task_id`、`reference_version`、`final_segment`、
`target`，并新增 `ExecutionStatus`。规划器和控制器必须使用同一次构建的消息包。
其他直接读写 Bspline 的节点也需重新编译。旧包录制的 Bspline 不能直接作为新控制器输入。
回放可从上游里程计、点云和任务重新生成轨迹。

在仓库根目录构建并加载工作区后，使用 `ros2 launch sentry_scan_adapter_cpp sentry_scan.launch.py` 启动。实车默认输出仍是 `/cmd_vel`。
核对工作区和速度发布源后再接入底盘。先做隔离测试时，使用独立 ROS 域和测试命名空间，
不要同时启动实车 launch。

```bash
./build.sh
source install/setup.bash
ros2 interface show scan_planner_msgs/msg/ReferencePath
ros2 interface show scan_planner_msgs/msg/RecoveryStatus
ros2 interface show scan_planner_msgs/msg/ExecutionStatus
```

## 参数与接口

实车入口读取 `sentry_planner.yaml` 和 `sentry_controllers.yaml`。
表中数值是本阶段的默认值，需结合验收记录确认。

| 参数 | 默认值 | 用途 |
|---|---:|---|
| fsm.finish_dist | 0.15 m | 最终目标 XY 误差须小于此值 |
| fsm.finish_speed | 0.10 m/s | 实测 XY 合速度须小于此值 |
| fsm.handoff_distance | 0.15 m | Mode 3 轨迹衔接允许的位置误差 |
| fsm.handoff_velocity | 0.25 m/s | Mode 3 初始化速度与实测速度允许的最大 XY 矢量差 |
| manager.max_vel | 0.50 m/s | 实车启动时与 max_vx、max_vy 取最小值，规划和控制共用 |
| manager.max_acc | 0.50 m/s² | 样条合加速度和正常跟踪的世界系速度变化率上限 |
| manager.max_jerk | 4.0 m/s³ | 单条样条的 XY 加加速度上限 |

样条利用三次均匀 B 样条各阶导数的控制点上界统一延长时间，保留优化后的几何形状。
相较旧版本，斜向或急弯轨迹可能耗时更长。上表的加加速度约束只覆盖单条参考样条，
不保证跨轨迹切换或底盘实测值也满足该上限。停车、撤权和数据超时允许直接输出零速度。

`/sentry_scan/planning/execution_status` 在跟踪期间按控制周期发布。用
`task_id`、`traj_id`、`reference_version` 与 Bspline 对照。授权编号代表一次执行授权，
同一导航任务在过期重启或恢复后可能获得新编号。参考版本号在本地接受参考更新时递增。
`target` 表示当前规划目标，沿用原有占据回退策略，可能与全局原始目标有差异。

| state | 含义 |
|---|---|
| TRACKING (0) | 正常跟踪。tracking_error、velocity_error 为 XY 误差模长，trajectory_progress 为时间比例 |
| EXPIRED (1) | 轨迹已到期，当前段停止。未到点时 FSM 从实测状态续规划 |
| REACHED (2) | 最终段同时满足距离与速度条件，FSM 复核里程计后结束 |
| INTERRUPTED (3) | 活动轨迹遇到心跳或里程计超时，控制器清轨迹并请求取消 |

终态消息是事件。FSM 也按绝对轨迹时间检查到期，可能在控制器上报 EXPIRED 前先撤权。
目标提交时若车辆已在容差内并停稳，FSM 可以直接完成，不发布样条。
执行状态描述局部段，全局任务完成仍由上游判断。

### Mode 3 完整路径刷新

全局端每 0.5 s 发布从当前车位到任务终点的完整路径，每次更新源时间戳。
同编号的改道只更新参考，换编号即使终点不变也会先撤销旧授权。
到达或 reset 后，同编号的 NORMAL 不会重新授权。

实车配置使用 `manager.reference_path_tracking=false`。每次刷新从衔接状态重新生成多项式初值。
调试日志中的 `dp` 和 `dv` 为旧样条与里程计的平面位置和速度误差。每次刷新仍触发规划，不复用旧样条未来段。

| handoff | 初始化方式 |
|---|---|
| trajectory | 两项误差均在阈值内，延续旧样条当前的位置、速度和加速度 |
| reanchored | 仅位置超限，起点回到实测位置，保留旧样条的速度和加速度 |
| limited | 速度超限，起点回到实测位置。令 w = fsm.handoff_velocity / dv，初速为实测速度加 w 倍的新旧速度差（旧样条速度减实测速度），初始加速度为旧样条加速度的 w 倍 |
| odometry | 旧段已过期或未在跟踪，使用实测位置、速度和零加速度 |

这些是优化前的初值。样条拟合和时间缩放仍可能改变发布的起始导数。验收时对照
`planning/bspline`、`body_pose` 和 `/cmd_vel`，检查入弯方向的制动是否被刷新打断。

### Mode 3 转角和坡口

使用多项式初值时，规划器将实车位置投影到上游原始三维折线，沿线向前取
`fsm.planning_horizon` 处的目标。保留横向末速度限制，取消按 30° 缩短前视和对衔接加速度的改写。
若终点因占据被截短或前视点被占据，仍走原有占据回退逻辑。
局部样条允许圆滑过渡，狭窄坡口需同时核对内侧净空和外侧过冲。

| 对照 | 初始化开关 | 贴合权重 | 检查项 |
|---|---|---:|---|
| A（82c6ae7） | false | 旧版关闭 | 仅将 manager.max_acc 调至 1.0 |
| B+C | false | 0.1 | 不拼接未来段，按本次局部参考段计算 XY 代价 |
| B+C 关闭代价 | false | 0.0 | 仅隔离贴合代价的影响，仍沿用 B+C 的转弯处理 |

B+C 仓库默认 `manager.max_acc=0.5`。与 A 比较时保持两组加速度上限相同。
在 `sentry_planner.yaml` 中调整 `optimization.lambda_reference_path`，可分别对照
0.05、0.1、0.3。每次只改一项，重启后核对规划器日志。记录过轴时的实际速度和指令速度，
并检查是否恰好发生 `handoff=reanchored` 或 `handoff=limited`。里程计反馈滞后时，单独贴合参考段仍可能过轴。

复测时固定起点、终点、2 Hz 刷新频率和速度参数。比较各版本的实测轨迹时，
以初始全局路线为基准，避免每次改道把已经发生的偏移算作零误差。
从正 X 沿负 X 接近原点、再沿正 Y 上坡时，记录转弯前的最小 Y、过轴后的最小 X、
上坡后反复跨越 Y 轴的次数，以及弯内到两条直线的最近距离峰值。
对照日志中的规划器实际速度上限。它参与刹车距离计算，调整它也会改变局部目标的末速度。

## 验收顺序

建议记录下列话题并对齐时间戳。使用自定义输出话题时请替换最后的 `/cmd_vel`。

```bash
ros2 bag record /sentry_scan/body_pose /sentry_scan/task/path_in \
  /sentry_scan/initial_path /sentry_scan/planning/bspline \
  /sentry_scan/planning/task_active /sentry_scan/planning/execution_status \
  /sentry_scan/planning/heartbeat /sentry_scan/planning/reset \
  /sentry_scan/task/recovery_status /cmd_vel /rosout
```

| 测试 | 通过条件 |
|---|---|
| Mode 1 近距离 | 0.10 m 目标在静止时直接完成，0.18 m 目标有可执行轨迹 |
| Mode 1 换目标 | 旧任务撤权。新任务局部规划失败期间不继续执行旧段 |
| Mode 2 逐点执行 | 时间耗尽不会跳过未到达的航点。中间航点沿用 waypoint_reached_distance |
| Mode 3 持续 2 Hz | 保持路线更新。旧段过期或任一衔接误差超限时，新段起点回到实测位置 |
| Mode 3 同任务改道 | mission_id 不变，正常巡航时 reference_version 递增，task_id 不变，/cmd_vel 不随刷新周期性归零 |
| Mode 3 同终点换任务 | 新编号先撤销旧授权，旧编号迟到不会改变新任务。新任务规划成功后获得新 task_id |
| Mode 3 末端 | 到达且停稳后撤权。停止上游路线发布后，无旧轨迹纠偏 |
| 斜向及变向 | 合速度不超过配置值，关注起步、换段、减速和耗时变化 |
| 取消与恢复 | reset 后旧轨迹不能复活。锁存期间 NORMAL 和错误编号的恢复候选不能放行 |

无进展超时和重试预算属于下一阶段。持续受阻时，本阶段可能重新尝试有效新段；
请在隔离模拟中复现受阻、断流、乱序和规划失败。对应回归用例在
`src/sentry_scan_adapter_cpp/test/test_execution_consistency.py` 和
`src/planner/plan_manage/test/test_controller_completion.py`。
