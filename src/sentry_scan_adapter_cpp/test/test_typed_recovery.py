"""Typed route updates and latched recovery, using private ROS topics without chassis access."""

import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry, Path as NavPath
import pytest
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from scan_planner_msgs.msg import Bspline, ReferencePath, RecoveryStatus
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker
import yaml

from test_super_lio_inputs import Driver
from test_mode3_reference_tracking import sample_bspline


LATCH = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def test_envelope_survives_frame_conversion_and_invalid_input_is_rejected(tmp_path):
    driver = Driver(tmp_path)
    forwarded, probes = [], []
    try:
        pub = driver.node.create_publisher(ReferencePath, "task/path_in", 10)
        tf_pub = driver.node.create_publisher(TFMessage, f"/{driver.namespace}/tf_static", LATCH)
        probe_pub = driver.node.create_publisher(PoseStamped, "task/goal_3d_in", 10)
        driver.node.create_subscription(ReferencePath, "initial_path", forwarded.append, 10)
        driver.node.create_subscription(PoseStamped, "goal_3d", probes.append, 10)
        driver.start("sentry_scan_adapter_cpp", "task_adapter")
        driver.wait(lambda: pub.get_subscription_count() and tf_pub.get_subscription_count()
                    and probe_pub.get_subscription_count())
        transform = TransformStamped()
        transform.header.frame_id, transform.child_frame_id = "odom", "map"
        transform.header.stamp = driver.node.get_clock().now().to_msg()
        transform.transform.translation.x, transform.transform.translation.y = 1.0, 2.0
        transform.transform.translation.z = 0.3
        transform.transform.rotation.w = 1.0

        def probe_tf():
            tf_pub.publish(TFMessage(transforms=[transform]))
            probe = PoseStamped()
            probe.header.frame_id = "map"
            probe.header.stamp = driver.node.get_clock().now().to_msg()
            probe.pose.orientation.w = 1.0
            probe_pub.publish(probe)
        driver.wait(lambda: bool(probes), feed=probe_tf)
        path = NavPath()
        path.header.frame_id = "map"
        path.header.stamp = driver.node.get_clock().now().to_msg()
        for x in (0.0, 1.0):
            pose = PoseStamped()
            pose.pose.position.x = x
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        pub.publish(ReferencePath(type=ReferencePath.RECOVERY, mission_id=2**40, recovery_id=42, path=path))
        driver.wait(lambda: bool(forwarded))
        message = forwarded[-1]
        assert message.type == ReferencePath.RECOVERY and message.recovery_id == 42
        assert message.mission_id == 2**40
        assert message.path.header.frame_id == "odom"
        point = message.path.poses[0].pose.position
        assert (point.x, point.y, point.z) == pytest.approx((1, 2, 0.3))
        for bad_type, bad_id in ((9, 0), (ReferencePath.NORMAL, 42), (ReferencePath.RECOVERY, 0)):
            pub.publish(ReferencePath(mission_id=101, type=bad_type, recovery_id=bad_id, path=path))
            driver.spin(0.07)
        pub.publish(ReferencePath(mission_id=0, path=path))
        driver.spin(0.1)
        path.header.frame_id = "missing_frame"
        pub.publish(ReferencePath(mission_id=101, path=path))
        driver.spin(0.1)
        path.header.frame_id = "odom"
        path.poses[0].pose.position.x = float("nan")
        pub.publish(ReferencePath(mission_id=101, path=path))
        driver.spin(0.1)
        assert len(forwarded) == 1
    finally:
        driver.close()


def test_builtin_publisher_emits_normal_wrapper(tmp_path):
    driver = Driver(tmp_path)
    received = []
    try:
        driver.node.create_subscription(ReferencePath, "initial_path", received.append, LATCH)
        odom_pub = driver.node.create_publisher(Odometry, "body_pose", 10)
        driver.start("sentry_scan_adapter_cpp", "reference_path_publisher", [
            "-p", "frame_id:=odom", "-p", "publish_delay_sec:=0.0",
            "-p", "publish_period_sec:=0.1", "-p", "waypoints:=[0.0,0.0,0.0,1.0,0.0,0.2]"])
        driver.wait(lambda: odom_pub.get_subscription_count())
        driver.wait(lambda: len(received) >= 2, feed=lambda: odom_pub.publish(driver.odom()))
        assert received[0].mission_id == received[1].mission_id != 0
        message = received[-1]
        assert message.type == ReferencePath.NORMAL and message.recovery_id == 0
        assert message.path.header.frame_id == "odom" and len(message.path.poses) == 2
        assert message.path.poses[-1].pose.position.z == pytest.approx(0.2)
    finally:
        driver.close()


@pytest.mark.parametrize("tracking", [False, True])
@pytest.mark.parametrize("persistent", [False, True])
def test_normal_updates_temporary_stop_and_correlated_recovery(tmp_path, tracking, persistent):
    driver = Driver(tmp_path)
    curves, statuses, commands, markers, occupancy = [], [], [], [], []
    wall, position_x, measured_speed = False, 0.0, 0.0
    try:
        driver.adapter()
        driver.node.create_subscription(Bspline, "planning/bspline", curves.append, 30)
        driver.node.create_subscription(RecoveryStatus, "task/recovery_status", statuses.append, LATCH)
        driver.node.create_subscription(Twist, "cmd_vel", commands.append, 30)
        driver.node.create_subscription(Marker, "global_list", markers.append, 10)
        driver.node.create_subscription(PointCloud2, "grid_map/occupancy", occupancy.append, qos_profile_sensor_data)
        pub = driver.node.create_publisher(ReferencePath, "task/path_in", 10)
        reset_pub = driver.node.create_publisher(Bool, "planning/reset", 10)
        source = Path(get_package_share_directory("scan_planner")) / "config/sentry_planner.yaml"
        params = yaml.safe_load(source.read_text())["/sentry_scan/scan_planner_node"]["ros__parameters"]
        params.update({"fsm.navi_mode": 3, "fsm.max_replan_fail_count": 2,
            "grid_map.frame_id": "odom", "visualization_frame_id": "odom",
            "grid_map.ground_height": -2.0, "grid_map.body_height": 0.075,
            "grid_map.need_extrinsic": False, "grid_map.strict_sensor_pairing": True,
            "grid_map.voxel_timeout": 0.2, "grid_map.sliding_map_size_x": 8.0,
            "grid_map.sliding_map_size_y": 8.0, "fsm.planning_horizon": 2.0,
            "manager.planning_horizon": 2.0, "manager.reference_path_tracking": tracking})
        config = tmp_path / "planner.yaml"
        config.write_text(yaml.safe_dump({"/**": {"ros__parameters": params}}))
        driver.start("scan_planner", "scan_planner_node", ["--params-file", str(config)])
        driver.start("sentry_scan_adapter_cpp", "task_adapter")
        driver.start("scan_planner", "closed_loop_controller", [
            "-p", "yaw_candidate_enabled:=false", "-p", "require_planner_heartbeat:=true"])

        def feed():
            imu = driver.odom()
            imu.pose.pose.position.x, imu.pose.pose.position.z = position_x - 0.2, 0.075
            imu.twist.twist.linear.x = measured_speed
            robot = driver.odom("base_footprint", imu.header.stamp)
            robot.pose.pose.position.x, robot.pose.pose.position.z = position_x, 0.075
            driver.velocity.publish(imu)
            driver.robot.publish(robot)
            driver.sensor.publish(imu)
            points = [(4 * math.cos(i * math.pi / 90), 4 * math.sin(i * math.pi / 90), z)
                      for i in range(180) for z in (-0.4, 0.0, 0.075, 0.4, 0.7)]
            if wall:
                points += [(position_x + 0.2, i * 0.05, 0.075) for i in range(-78, 79)] * 4
            driver.cloud.publish(create_cloud_xyz32(imu.header, points))

        def spin(seconds):
            for _ in range(max(1, math.ceil(seconds / 0.05))):
                feed()
                driver.spin(0.05)

        def route(bend=False, kind=ReferencePath.NORMAL, recovery_id=0, mission=101):
            path = NavPath()
            path.header.frame_id = "odom"
            path.header.stamp = driver.node.get_clock().now().to_msg()
            xy = [(0, 0), (0.8, 0), (1.6, 0), (2.4, 0), (3.2, 0), (4, 0)]
            if bend:
                xy = [(0, 0), (0, 0.8), (0.8, 0.8), (1.6, 0.8), (2.4, 0.4), (3.2, 0), (4, 0)]
            for x, y in xy:
                pose = PoseStamped()
                pose.header = path.header
                pose.pose.position.x, pose.pose.position.y = float(x), float(y)
                pose.pose.orientation.w = 1.0
                path.poses.append(pose)
            return ReferencePath(type=kind, mission_id=mission, recovery_id=recovery_id, path=path)

        def globals_count():
            return sum(m.id == 0 and bool(m.points) for m in markers)

        def required():
            return [s for s in statuses if s.state == RecoveryStatus.REQUIRED]

        driver.wait(lambda: pub.get_subscription_count() and occupancy, feed=feed)
        spin(0.25)
        pub.publish(route())
        driver.wait(lambda: curves and any(abs(c.linear.x) > 0.01 for c in commands), feed=feed)
        # Identical routes remain valid ordinary updates; no internal period is needed.
        for _ in range(2):
            spin(0.5)
            before = len(curves)
            pub.publish(route())
            driver.wait(lambda: len(curves) > before, feed=feed)
        assert globals_count() == 3
        # A stationary vehicle falls behind the two straight segments. The planner
        # re-anchors position while retaining a velocity limited by the handoff bound.
        assert math.dist(sample_bspline(curves[-1], 2)[0], (position_x, 0.0, 0.075)) < 0.01
        # Match that velocity before testing the in-tolerance turn handoff. Otherwise
        # the velocity error alone can legitimately trigger another re-anchor.
        measured_speed = params["fsm.handoff_velocity"]
        spin(0.1)
        before = len(curves)
        pub.publish(route(True))
        driver.wait(lambda: globals_count() == 4 and len(curves) > before, feed=feed)
        old, new = curves[-2:]
        stamp = lambda value: value.sec + value.nanosec * 1e-9
        duration = old.knots[-old.order - 1] - old.knots[old.order]
        sample = round(min(1.0, max(0.0, (stamp(new.start_time) - stamp(old.start_time)) / duration)) * 1000)
        expected_start = sample_bspline(old, 1001)[sample]
        optimized_start = sample_bspline(new, 2)[0]
        # The spline fit has soft boundary constraints. Check which start it follows.
        assert math.dist(optimized_start, expected_start) < math.dist(
            optimized_start, (position_x, 0.0, 0.075))

        wall = True
        measured_speed = 0.0 if persistent else 0.4
        if not persistent:
            driver.wait(lambda: "to EMERGENCY_STOP" in (tmp_path / "scan_planner_node.log").read_text(),
                        feed=feed)
            spin(0.25)
            assert not required()
            before = len(curves)
            commands.clear()
            pub.publish(route())
            spin(0.2)
            assert len(curves) == before
            assert commands and all(c.linear.x == c.linear.y == 0 for c in commands)
            wall = False
            position_x = -0.4
            spin(0.6)
            measured_speed = 0.0
            driver.wait(lambda: len(curves) > before, feed=feed)
            assert abs(sample_bspline(curves[before], 2)[0, 0] - position_x) < 0.1
            assert not required()
            return

        driver.wait(lambda: bool(required()), feed=feed)
        spin(0.2)
        request = required()[-1]
        assert request.mission_id == 101
        assert request.recovery_id != 0 and request.header.frame_id == "odom"
        assert request.current_body_pose.position.x == pytest.approx(position_x)
        assert request.goal_ground.x == pytest.approx(4.0)
        before = len(curves)
        commands.clear()
        pub.publish(route())
        pub.publish(route(True, ReferencePath.RECOVERY, request.recovery_id + 1))
        spin(0.25)
        assert len(curves) == before and len(required()) == 1
        assert commands and all(c.linear.x == c.linear.y == 0 for c in commands)
        # Correct id alone must not unlock a still-colliding candidate.
        pub.publish(route(True, ReferencePath.RECOVERY, request.recovery_id))
        driver.wait(lambda: "RECOVERY local validation failed" in (tmp_path / "scan_planner_node.log").read_text(),
                    feed=feed)
        assert len(curves) == before
        assert not any(s.state == RecoveryStatus.RESUMED for s in statuses)

        wall = False
        position_x, measured_speed = -0.4, 0.4
        spin(0.6)
        pub.publish(route(True, ReferencePath.RECOVERY, request.recovery_id))
        spin(1.1)  # Candidate must expire while feedback still says the chassis is moving.
        measured_speed = 0.0
        spin(0.2)
        assert len(curves) == before
        # A different mission cannot use the current mission's recovery token.
        pub.publish(route(True, ReferencePath.RECOVERY, request.recovery_id, mission=102))
        spin(0.25)
        assert len(curves) == before
        old_normal = route()
        pub.publish(route(True, ReferencePath.RECOVERY, request.recovery_id))
        driver.wait(lambda: len(curves) > before and any(s.state == RecoveryStatus.RESUMED for s in statuses),
                    timeout=10, feed=feed)
        assert abs(sample_bspline(curves[before], 2)[0, 0] - position_x) < 0.1
        assert statuses[-1].mission_id == 101
        assert statuses[-1].state == RecoveryStatus.RESUMED and statuses[-1].recovery_id == request.recovery_id
        spin(0.1)
        global_before = globals_count()
        pub.publish(route(False, ReferencePath.RECOVERY, request.recovery_id))
        pub.publish(old_normal)  # NORMAL queued before recovery completion cannot replace the recovered route.
        spin(0.2)
        assert globals_count() == global_before
        pub.publish(route())
        driver.wait(lambda: globals_count() > global_before, feed=feed)

        wall = True
        driver.wait(lambda: len(required()) == 2, timeout=10, feed=feed)
        second = required()[-1]
        assert second.recovery_id != request.recovery_id
        spin(0.2)
        before = len(curves)
        wall = False
        position_x = -0.8
        spin(0.6)
        pub.publish(route(True, ReferencePath.RECOVERY, request.recovery_id))
        spin(0.2)
        assert len(curves) == before
        reset_pub.publish(Bool(data=True))
        driver.wait(lambda: statuses[-1].state == RecoveryStatus.CANCELLED, feed=feed)
        assert statuses[-1].mission_id == 101
        assert statuses[-1].recovery_id == second.recovery_id
        pub.publish(route(True, ReferencePath.RECOVERY, second.recovery_id))
        spin(0.2)
        assert len(curves) == before
        pub.publish(route())
        spin(0.25)
        assert len(curves) == before
        pub.publish(route(mission=102))
        driver.wait(lambda: len(curves) > before, timeout=10, feed=feed)
    finally:
        driver.close()
