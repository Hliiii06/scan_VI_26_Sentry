"""Exercise both Mode 1 inputs through the real adapter and planner, without a controller."""

import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import Marker
import yaml


@pytest.mark.parametrize("with_ground", [False, True])
def test_manual_goal_inputs(tmp_path, with_ground):
    namespace = f"manual_goal_test_{os.getpid()}"
    tf_topic = f"/{namespace}/tf_static"
    context = rclpy.context.Context()
    rclpy.init(context=context)
    node = rclpy.create_node(
        "driver", namespace=namespace, context=context,
        cli_args=["--ros-args", "-r", f"/tf_static:={tf_topic}"],
    )
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    processes = []
    logs = []
    markers = []
    forwarded = []
    node.create_subscription(Marker, "goal_point", markers.append, 20)
    node.create_subscription(PoseStamped, "goal_3d", forwarded.append, 10)
    rviz = node.create_publisher(PoseStamped, "task/goal_in", 1)
    spatial = node.create_publisher(PoseStamped, "task/goal_3d_in", 1)
    direct = node.create_publisher(PoseStamped, "goal_3d", 1)
    odom_pub = node.create_publisher(Odometry, "body_pose", qos_profile_sensor_data)
    odom = Odometry()
    odom.header.frame_id = "odom"
    odom.pose.pose.position.z = 0.35
    odom.pose.pose.orientation.w = 1.0
    publish_odom = False

    def spin(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if publish_odom:
                odom.header.stamp = node.get_clock().now().to_msg()
                odom_pub.publish(odom)
            executor.spin_once(timeout_sec=0.02)

    def start(package, executable, extra):
        log = (tmp_path / f"{executable}.log").open("w+")
        logs.append(log)
        processes.append(subprocess.Popen(
            [str(Path(get_package_prefix(package)) / "lib" / package / executable),
             "--ros-args", "-r", f"__ns:=/{namespace}",
             "-r", f"/tf_static:={tf_topic}", *extra],
            stdout=log, stderr=subprocess.STDOUT,
            env={**os.environ, "ROS_LOG_DIR": str(tmp_path / "ros_logs")},
        ))

    def goal(x=1.2, y=0.4, z=0.85, frame="odom"):
        msg = PoseStamped()
        msg.header.frame_id = frame
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = x, y, z
        msg.pose.orientation.w = 1.0
        return msg

    def expect_goal(publisher, msg, expected):
        previous = len(markers)
        msg.header.stamp = node.get_clock().now().to_msg()
        publisher.publish(msg)
        deadline = time.monotonic() + 3.0
        while len(markers) == previous and time.monotonic() < deadline:
            spin(0.02)
        assert len(markers) == previous + 1
        p = markers[-1].pose.position
        assert (p.x, p.y, p.z) == pytest.approx(expected)
        assert markers[-1].header.frame_id == "odom"

    def expect_rejected(publisher, msg):
        previous = len(markers)
        previous_forwarded = len(forwarded)
        publisher.publish(msg)
        spin(0.25)
        assert len(markers) == previous
        if publisher is spatial:
            assert len(forwarded) == previous_forwarded

    try:
        source_config = Path(get_package_share_directory("scan_planner")) / "config/sentry_planner.yaml"
        config = tmp_path / "planner.yaml"
        params = yaml.safe_load(source_config.read_text())["/sentry_scan/scan_planner_node"]
        config.write_text(yaml.safe_dump({"/**": params}))
        extra = ["--params-file", str(config), "-r", "move_base_simple/goal:=goal",
                 "-p", "grid_map.frame_id:=odom", "-p", "visualization_frame_id:=odom",
                 "-p", "grid_map.ground_height:=-2.0"]
        if with_ground:
            ground = tmp_path / "ground.txt"
            ground.write_text("# cell 10 x0 -10 y0 -10 nx 3 ny 3\n" + "0.4 0.4 0.4\n" * 3)
            extra += ["-p", f"grid_map.ground_grid_file:={ground}",
                      "-p", "grid_map.body_height:=0.2"]
        start("scan_planner", "scan_planner_node", extra)
        start("sentry_scan_adapter_cpp", "task_adapter", [])

        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            assert all(p.poll() is None for p in processes), "A test node exited during startup"
            if (rviz.get_subscription_count() and spatial.get_subscription_count()
                    and direct.get_subscription_count() >= 2
                    and odom_pub.get_subscription_count()):
                break
            spin(0.05)
        else:
            pytest.fail("Adapter/planner subscriptions did not become ready")
        assert all(p.poll() is None for p in processes)

        # Manual goals must wait for initial odometry on both inputs.
        spatial.publish(goal())
        rviz.publish(goal(z=0.0))
        spin(0.25)
        assert not markers
        publish_odom = True
        spin(0.3)

        # RViz uses initial body height (or terrain); 3D preserves explicit z.
        rviz_z = 0.6 if with_ground else 0.35
        expect_goal(rviz, goal(z=0.0), (1.2, 0.4, rviz_z))
        expect_goal(spatial, goal(), (1.2, 0.4, 0.85))
        expect_goal(spatial, goal(z=-0.5), (1.2, 0.4, -0.5))

        # Transform the complete 3D pose before it reaches the FSM.
        broadcaster = StaticTransformBroadcaster(node)
        transform = TransformStamped()
        transform.header.stamp = node.get_clock().now().to_msg()
        transform.header.frame_id = "odom"
        transform.child_frame_id = "test_goal_frame"
        transform.transform.translation.x = 0.5
        transform.transform.translation.y = -0.25
        transform.transform.translation.z = 0.4
        transform.transform.rotation.w = 1.0
        broadcaster.sendTransform(transform)
        spin(0.3)
        expect_goal(spatial, goal(frame="test_goal_frame"), (1.7, 0.15, 1.25))
        p = forwarded[-1].pose.position
        assert (p.x, p.y, p.z) == pytest.approx((1.7, 0.15, 1.25))
        assert forwarded[-1].header.frame_id == "odom"

        # Switching back to RViz must retain its original initial height.
        odom.pose.pose.position.z = 0.5
        spin(0.1)
        expect_goal(rviz, goal(x=1.5, z=0.0), (1.5, 0.4, rviz_z))

        for frame in ("", "unknown_goal_frame"):
            expect_rejected(spatial, goal(frame=frame))
        stale = goal()
        stale.header.stamp.sec -= 10
        expect_rejected(spatial, stale)
        future = goal()
        future.header.stamp.sec += 10
        expect_rejected(spatial, future)
        expect_rejected(spatial, goal(x=float("nan")))
        expect_rejected(spatial, goal(z=float("inf")))
        expect_rejected(direct, goal(frame="wrong_frame"))
        expect_rejected(direct, goal(z=float("nan")))
        expect_goal(spatial, goal(x=1.6, z=0.7), (1.6, 0.4, 0.7))
        assert all(p.poll() is None for p in processes)
    finally:
        for process in processes:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
        for process in processes:
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=5)
        for log in logs:
            log.seek(0)
            print(log.read())
            log.close()
        executor.remove_node(node)
        executor.shutdown()
        node.destroy_node()
        context.shutdown()
