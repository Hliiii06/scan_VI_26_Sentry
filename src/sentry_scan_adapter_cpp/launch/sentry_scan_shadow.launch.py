"""VI_27_Navigation / Super-LIO → SCAN 实车接入入口。

Super-LIO 位姿、速度、点云 → rm_input_adapter → body_pose / sensor_pose / cloud
    → scan_planner_node → planning/bspline → closed_loop_controller
    → controller_cmdvel_topic（默认 /cmd_vel，对接上游 UART 的 twist_topic）。

目标/ReferencePath 经 task_adapter 转换到规划系（默认 odom），保留 NORMAL/RECOVERY 和恢复编号。
Mode3 正常接收全局周期更新；失败达上限后锁存停车，匹配 RECOVERY 验证通过才恢复执行。
Mode 2 航点直接使用规划系坐标；Mode 3 默认接收外部 Path，显式给出
reference_path_file 时才启动 YAML 路线发布器，周期输入持续触发重规划。

点云射线原点来自同 stamp 的 /lio/odom/lidar_fre 与配置外参，默认不依赖
上游当前缺少的 odom->base_link/lidar_link TF。map 任务仍需要 map->odom。
本入口不启动 UART、Nav2、LIO、重定位或模拟器；这些由上游部署启动。
replay:=true 时需独立 ROS_DOMAIN_ID、/clock 及隔离的 controller_cmdvel_topic。
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NAMESPACE = "sentry_scan"


def _as_bool(value):
    return str(value).lower() in ("1", "true", "yes", "on")


def _params_from_file(yaml_path):
    """读取参数文件里所有节点的 ros__parameters（用于航点/参考路线这类只有一段的文件）。

    这些示例文件里的 key 是 `/sentry_sim/<node>`，直接作为 params-file 传给
    `/sentry_scan/<node>` 不会生效，因此在这里按键名无关的方式取出并作为 dict 覆盖。
    """
    with open(yaml_path) as handle:
        data = yaml.safe_load(handle) or {}
    merged = {}
    for value in data.values():
        if isinstance(value, dict):
            merged.update(value.get("ros__parameters", {}))
    return merged


def _namespace_params(yaml_path, node_name, overrides):
    """读取仿真/共享 YAML 中该节点名的参数块，并叠加影子覆盖。

    复用 `sentry_planner.yaml` / `sentry_controllers.yaml` 作为参数的**唯一来源**，
    只把命名空间从 /sentry_sim 换成 /sentry_scan，避免复制一份会漂移的配置。
    """
    with open(yaml_path) as handle:
        data = yaml.safe_load(handle) or {}
    block = {}
    for key, value in data.items():
        if key.split("/")[-1] == node_name and isinstance(value, dict):
            block.update(value.get("ros__parameters", {}))
    block.update(overrides)
    return block


def _setup(context):
    adapter_share = get_package_share_directory("sentry_scan_adapter_cpp")
    scan_share = get_package_share_directory("scan_planner")
    contract_yaml = os.path.join(adapter_share, "config", "shadow_contract.yaml")
    planner_yaml = os.path.join(scan_share, "config", "sentry_planner.yaml")
    controllers_yaml = os.path.join(scan_share, "config", "sentry_controllers.yaml")
    rviz_config = os.path.join(adapter_share, "launch", "sentry_scan_shadow.rviz")

    def value(name):
        return LaunchConfiguration(name).perform(context)

    navi_mode = int(value("navi_mode"))
    if navi_mode not in (1, 2, 3):
        raise RuntimeError("navi_mode must be 1 (RViz goal), 2 (waypoints) or 3 (reference path)")

    keypoints_file = value("keypoints_file")
    reference_path_file = value("reference_path_file")
    if navi_mode == 2 and (not keypoints_file or not os.path.isfile(keypoints_file)):
        raise RuntimeError("navi_mode=2 requires keypoints_file to reference an existing YAML")
    if navi_mode != 3 and reference_path_file:
        raise RuntimeError("reference_path_file is only valid when navi_mode=3")
    if reference_path_file and not os.path.isfile(reference_path_file):
        raise RuntimeError("reference_path_file must reference an existing YAML")

    planning_frame = value("planning_frame")
    task_frame = value("task_frame")
    body_frame = value("body_frame")
    sensor_frame = value("sensor_frame")
    use_sim_time = _as_bool(value("use_sim_time"))
    replay = _as_bool(value("replay"))
    if replay and not use_sim_time:
        raise RuntimeError("replay:=true requires use_sim_time:=true (bag /clock)")
    if use_sim_time and not replay:
        raise RuntimeError(
            "use_sim_time:=true only allowed with replay:=true (needs a /clock source)")
    if replay:
        domain = os.environ.get("ROS_DOMAIN_ID", "")
        if domain in ("", "0"):
            raise RuntimeError(
                "replay:=true requires an explicit isolated ROS_DOMAIN_ID (not unset/0): the replay "
                "must not share the vehicle's domain")

    robot_height = float(value("robot_height"))
    robot_radius = float(value("robot_radius"))
    safety_margin = float(value("safety_margin"))
    half_h = 0.5 * robot_height
    body_height_arg = value("body_height").strip()
    body_height = float(body_height_arg) if body_height_arg else half_h
    z_up_arg = value("inflation_z_up").strip()
    z_down_arg = value("inflation_z_down").strip()
    z_up = float(z_up_arg) if z_up_arg else half_h
    z_down = float(z_down_arg) if z_down_arg else half_h
    strict_pairing = _as_bool(value("strict_sensor_pairing"))
    pairing_tolerance = float(value("sensor_pairing_tolerance"))
    start_rviz = _as_bool(value("start_rviz"))
    log_dir = os.path.expanduser(value("shadow_log_dir"))
    # 默认保留 YAML；只有显式给出启动参数时才覆盖贴合开关。
    tracking_arg = value("reference_path_tracking").strip()
    tracking_overrides = ({"manager.reference_path_tracking": _as_bool(tracking_arg)}
                          if tracking_arg else {})

    # 直连实车版本：适配器直接消费实车话题（断流闸门与命令闸门已移除）
    adapter_odom = value("odom_topic")
    adapter_velocity = value("velocity_topic")
    adapter_cloud = value("cloud_topic")

    common = {"use_sim_time": use_sim_time}
    # Keep the planar speed envelope within both body-axis limits for all yaw angles.
    planner = _namespace_params(planner_yaml, "scan_planner_node", {})
    controller = _namespace_params(controllers_yaml, "closed_loop_controller", {})
    speed = min(planner["manager.max_vel"], controller["max_vx"], controller["max_vy"])
    nodes = [
        LogInfo(msg="Super-LIO -> SCAN -> closed_loop_controller; cmd_vel output: "
                    + value("controller_cmdvel_topic")
                    + ". No UART/Nav2/LIO/simulator started by this launch."),
        LogInfo(msg="Planner config: " + planner_yaml
                    + "; reference_path_tracking source: "
                    + ("launch argument=" + tracking_arg if tracking_arg else "YAML")),
        Node(
            package="sentry_scan_adapter_cpp", executable="rm_input_adapter",
            name="rm_input_adapter",
            namespace=NAMESPACE, output="screen",
            parameters=[contract_yaml, common, {
                "planning_frame": planning_frame, "task_frame": task_frame,
                "body_frame": body_frame, "sensor_frame": sensor_frame,
                "velocity_frame": value("velocity_frame"),
                "odom_topic": adapter_odom,
                "velocity_topic": adapter_velocity,
                "cloud_topic": adapter_cloud,
                "sensor_pose_topic": value("sensor_pose_topic"),
                "sensor_pose_frame": value("sensor_pose_frame"),
                "max_source_age": float(value("max_source_age")),
                "max_receive_age": float(value("max_receive_age")),
                "tf_future_tolerance": float(value("tf_future_tolerance")),
                "odom_in_planning_frame": _as_bool(value("odom_in_planning_frame")),
                "require_tf": _as_bool(value("require_tf")),
                "require_center_velocity": _as_bool(value("require_center_velocity")),
                "cloud_assume_planning_frame": _as_bool(value("cloud_assume_planning_frame")),
            }],
        ),
        Node(
            package="scan_planner", executable="scan_planner_node", name="scan_planner_node",
            namespace=NAMESPACE, output="screen",
            remappings=[("move_base_simple/goal", "goal")],
            parameters=[
                _namespace_params(planner_yaml, "scan_planner_node", {
                    **common,
                    "fsm.navi_mode": navi_mode,
                    "manager.max_vel": speed,
                    **tracking_overrides,
                    "grid_map.sensor_type": "lidar",
                    "grid_map.frame_id": planning_frame,
                    # adapter 已把云与射线原点转换到规划系，且外参已在 TF 中体现。
                    "grid_map.cloud_is_world": True,
                    "grid_map.need_extrinsic": False,
                    "grid_map.strict_sensor_pairing": strict_pairing,
                    "grid_map.sensor_pairing_tolerance": pairing_tolerance,
                    # 不加载地面网格：RViz 目标高度沿用初始 body_pose z；三维入口使用消息 z。
                    "grid_map.ground_grid_file": "",
                    "grid_map.body_height": body_height,
                    "grid_map.double_cylinder_radius": robot_radius,
                    "grid_map.double_cylinder_offset": 0.0,
                    "grid_map.safety_margin": safety_margin,
                    "grid_map.obstacles_inflation_z_up": z_up,
                    "grid_map.obstacles_inflation_z_down": z_down,
                    "visualization_frame_id": planning_frame,
                }),
            ] + ([_params_from_file(keypoints_file)] if keypoints_file else []),
        ),
        Node(
            package="scan_planner", executable="closed_loop_controller", name="closed_loop_controller",
            namespace=NAMESPACE, output="screen",
            parameters=[_namespace_params(controllers_yaml, "closed_loop_controller", {
                **common,
                "max_speed": speed,
                "max_acc": planner["manager.max_acc"],
                "finish_dist": planner["fsm.finish_dist"],
                "finish_speed": planner["fsm.finish_speed"],
                "yaw_mode": "hold",
                "spin_rate": 0.0,
                # 直连实车：MCU 保留朝向所有权，不接管 yaw
                "yaw_candidate_enabled": False,
            })],
            remappings=[("cmd_vel", value("controller_cmdvel_topic"))],
        ),
        Node(
            package="sentry_scan_adapter_cpp", executable="task_adapter", name="task_adapter",
            namespace=NAMESPACE, output="screen",
            parameters=[contract_yaml, common, {"planning_frame": planning_frame}],
        ),
    ]

    # 不加载地面网格，也不预设初始位姿：Mode 1 的 RViz 目标高度沿用初始 body_pose z
    # （grid_map.ground_grid_file 为空时的既有语义），真实初始位姿由输入决定。
    # Mode 3 默认消费外部全局 Path；仅显式提供 YAML 时启动内置路线发布器。
    if navi_mode == 3 and reference_path_file:
        nodes.append(Node(
            package="sentry_scan_adapter_cpp", executable="reference_path_publisher",
            name="reference_path_publisher", namespace=NAMESPACE, output="screen",
            remappings=[("initial_path", "task/path_in")],
            parameters=[_params_from_file(reference_path_file), common],
        ))

    if start_rviz and not os.path.exists(rviz_config):
        # 不静默失败：配置缺失时 rviz2 会打开一个空显示列表，很难排查。
        print("[WARN] start_rviz:=true 但找不到 RViz 配置: %s\n"
              "       请先 `scripts/build.sh` 重新安装（setup.py 需包含 launch/*.rviz）；"
              "或先用 start_rviz:=false 启动。" % rviz_config)
    if start_rviz:
        nodes.append(Node(
            package="rviz2", executable="rviz2", name="rviz2", namespace=NAMESPACE,
            output="screen", arguments=["-d", rviz_config], parameters=[common],
        ))

    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("navi_mode", default_value="3",
                              description="1=RViz 目标, 2=参数航点, 3=参考路线"),
        DeclareLaunchArgument("keypoints_file", default_value="",
                              description="navi_mode=2 的航点参数 YAML（机体参考中心 XYZ）"),
        DeclareLaunchArgument("reference_path_file", default_value="",
                              description="navi_mode=3 可选参考路线 YAML（地面 z）；留空仅接收外部 Path"),
        DeclareLaunchArgument("reference_path_tracking", default_value="",
                              description="留空跟随 YAML，true 启用 Mode3 参考段初始化与贴合代价，false 允许复用旧局部轨迹前段"),
        DeclareLaunchArgument("planning_frame", default_value="odom"),
        DeclareLaunchArgument("task_frame", default_value="map"),
        DeclareLaunchArgument("body_frame", default_value="base_footprint"),
        DeclareLaunchArgument("sensor_frame", default_value="lidar_link"),
        DeclareLaunchArgument("velocity_frame", default_value="odom"),
        DeclareLaunchArgument("odom_topic", default_value="/lio/robo_odom/imu_fre"),
        DeclareLaunchArgument("velocity_topic", default_value="/lio/odom/imu_fre"),
        DeclareLaunchArgument("cloud_topic", default_value="/lio/cloud_world"),
        DeclareLaunchArgument("sensor_pose_topic", default_value="/lio/odom/lidar_fre",
                              description="与点云同 stamp 的 IMU 位姿；留空时改用雷达 TF"),
        DeclareLaunchArgument("sensor_pose_frame", default_value="base_link",
                              description="sensor_pose_topic 的 child_frame_id（Super-LIO IMU 系）"),
        DeclareLaunchArgument("max_source_age", default_value="0.5"),
        DeclareLaunchArgument("max_receive_age", default_value="0.5"),
        DeclareLaunchArgument("tf_future_tolerance", default_value="0.15",
                              description="同一时刻 TF 与消息并发到达时，允许用最新 TF 顶替的最大偏差"),
        DeclareLaunchArgument("odom_in_planning_frame", default_value="true",
                              description="里程计消息已在规划系时直接使用 Super-LIO 机器人中心位姿"),
        DeclareLaunchArgument("require_tf", default_value="true"),
        DeclareLaunchArgument("require_center_velocity", default_value="false",
                              description="true = 没有杆臂补偿时拒绝速度（twist 置零）"),
        DeclareLaunchArgument("cloud_assume_planning_frame", default_value="false"),
        DeclareLaunchArgument("robot_height", default_value="0.20"),
        DeclareLaunchArgument("robot_radius", default_value="0.26"),
        DeclareLaunchArgument("safety_margin", default_value="0.0",
                              description="碰撞包络余量；用户未给出，保持 0，不当作实车阈值"),
        DeclareLaunchArgument("body_height", default_value="0.16",
                              description="机体参考中心相对地面高度；留空 = robot_height/2"),
        DeclareLaunchArgument("inflation_z_up", default_value="0.05", description="留空 = robot_height/2"),
        DeclareLaunchArgument("inflation_z_down", default_value="0.0", description="留空 = robot_height/2"),
        DeclareLaunchArgument("strict_sensor_pairing", default_value="true",
                              description="GridMap 要求云与其射线原点按时间戳配对"),
        DeclareLaunchArgument("sensor_pairing_tolerance", default_value="0.02"),
        DeclareLaunchArgument("map_update_topic", default_value="grid_map/cloud_update",
                              description="规划地图接受新点云的心跳话题"),
        DeclareLaunchArgument("max_map_age", default_value="0.5",
                              description="心跳超过该时间影子输出归零"),
        DeclareLaunchArgument("start_rviz", default_value="true"),
        DeclareLaunchArgument("controller_cmdvel_topic", default_value="/cmd_vel",
                              description="跟踪器 Twist 输出；匹配 VI_27_Navigation UART 的 twist_topic"),
        DeclareLaunchArgument("use_sim_time", default_value="false",
                              description="仅回放时为 true，且必须有 /clock"),
        DeclareLaunchArgument("replay", default_value="false",
                              description="true = 回放模式：要求隔离的 ROS_DOMAIN_ID 与 use_sim_time"),
        DeclareLaunchArgument("shadow_log_dir", default_value="log/shadow",
                              description="影子候选速度记录目录（相对当前工作目录）"),
        OpaqueFunction(function=_setup),
    ])
