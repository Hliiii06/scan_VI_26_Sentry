# rebuild 第一阶段实车验收

本阶段从 `feature/adapt_27_Nav` 的 `b5c84f7` 开始。全局规划器继续以 2 Hz 发布
`ReferencePath`。相同内容的 NORMAL 仍会触发局部规划。恢复锁存、RECOVERY 编号匹配和
`RecoveryStatus` 接口沿用原协议。全局端仍需在任务结束时停止发布，取消时先停发再 reset。

## 部署范围

`scan_planner_msgs/msg/Bspline` 新增 `task_id`、`reference_version`、`final_segment`、
`target`，并新增 `ExecutionStatus`。规划器和控制器必须使用同一次构建的消息包。
其他直接读写 Bspline 的节点也需重新编译。旧包录制的 Bspline 不能直接作为新控制器输入。
回放可从上游里程计、点云和任务重新生成轨迹。

在仓库根目录构建后，按现有方式启动。实车默认输出仍是 `/cmd_vel`。
核对工作区和速度发布源后再接入底盘。先做隔离测试时，使用独立 ROS 域和测试命名空间，
不要同时启动实车 launch。

```bash
./build.sh
source install/setup.bash
ros2 interface show scan_planner_msgs/msg/ExecutionStatus
```

## 参数与接口

实车入口读取 `sentry_planner.yaml` 和 `sentry_controllers.yaml`。
表中数值是本阶段的默认值，需结合验收记录确认。

| 参数 | 默认值 | 用途 |
|---|---:|---|
| fsm.finish_dist | 0.15 m | 最终目标 XY 误差须小于此值 |
| fsm.finish_speed | 0.10 m/s | 实测 XY 合速度须小于此值 |
| fsm.handoff_distance | 0.15 m | Mode 3 轨迹衔接允许的位置误差，也用于判断旧末点与新路径的 XY 距离 |
| fsm.handoff_velocity | 0.25 m/s | Mode 3 新旧轨迹衔接允许的速度矢量误差 |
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

### Mode 3 滚动路径

全局端只发送前方一段路径时，车速为 0.36 m/s、更新频率为 2 Hz，路径末点每次约前移
0.18 m，超过默认到点容差。此时 FSM 检查旧末点能否投影到新路径的线段上，且横向误差
在 `fsm.handoff_distance` 内。若新路径沿该段继续延伸，末点也没有朝车身折返，
则保留执行授权，仍按新路径重规划。否则会记录 `NORMAL replaces route` 并撤销旧授权。

`ReferencePath` 没有全局任务编号，几何判断无法区分沿同一路线延伸的新任务。
若切换任务必须先停车，请先停发旧路径并 reset，再发布新路径。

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
| Mode 3 滚动末点 | 直线巡航时末点每次前移约 0.18 m，reference_version 递增、task_id 不变，/cmd_vel 不随路径刷新周期性归零。反向换目标时撤销旧授权 |
| Mode 3 末端 | 到达且停稳后撤权。停止上游路线发布后，无旧轨迹纠偏 |
| 斜向及变向 | 合速度不超过配置值，关注起步、换段、减速和耗时变化 |
| 取消与恢复 | reset 后旧轨迹不能复活。锁存期间 NORMAL 和错误编号的恢复候选不能放行 |

无进展超时和重试预算属于下一阶段。持续受阻时，本阶段可能重新尝试有效新段；
请在隔离模拟中复现受阻、断流、乱序和规划失败。对应回归用例在
`src/sentry_scan_adapter_cpp/test/test_execution_consistency.py` 和
`src/planner/plan_manage/test/test_controller_completion.py`。
