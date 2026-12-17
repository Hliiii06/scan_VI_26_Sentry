"""Super-LIO inputs and Mode3 execution using private topics, without any TF or UART."""

import math
import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path as NavPath
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from scan_planner_msgs.msg import Bspline, ReferencePath
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from visualization_msgs.msg import Marker
import yaml


class Driver:
    def __init__(self, directory):
        self.directory = directory
        self.namespace = f"super_lio_test_{os.getpid()}_{time.monotonic_ns()}"
        self.context = rclpy.context.Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node("driver", namespace=self.namespace, context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.processes = []
        self.logs = []
        self.bodies, self.sensors, self.clouds, self.health = [], [], [], []
        for message_type, topic, output in [
            (Odometry, "body_pose", self.bodies), (Odometry, "sensor_pose", self.sensors),
            (PointCloud2, "cloud", self.clouds), (DiagnosticArray, "health", self.health),
        ]:
            self.node.create_subscription(message_type, topic, output.append, 20)
        self.robot = self.node.create_publisher(Odometry, "robot_in", 10)
        self.velocity = self.node.create_publisher(Odometry, "velocity_in", 10)
        self.sensor = self.node.create_publisher(Odometry, "sensor_in", 10)
        self.cloud = self.node.create_publisher(PointCloud2, "cloud_in", 10)
        self.last_feed = 0.0

    def start(self, package, executable, extra=()):
        log = (self.directory / f"{executable}.log").open("w+")
        self.logs.append(log)
        self.processes.append(subprocess.Popen(
            [str(Path(get_package_prefix(package)) / "lib" / package / executable),
             "--ros-args", "-r", f"__ns:=/{self.namespace}",
             "-r", f"/tf:=/{self.namespace}/tf",
             "-r", f"/tf_static:=/{self.namespace}/tf_static", *extra],
            stdout=log, stderr=subprocess.STDOUT,
            env={**os.environ, "ROS_LOG_DIR": str(self.directory / "ros_logs")},
        ))

    def adapter(self):
        remaps = []
        for source, target in [
            ("/lio/robo_odom/imu_fre", "robot_in"),
            ("/lio/odom/imu_fre", "velocity_in"),
            ("/lio/odom/lidar_fre", "sensor_in"),
            ("/lio/cloud_world", "cloud_in"),
        ]:
            remaps += ["-r", f"{source}:=/{self.namespace}/{target}"]
        self.start("sentry_scan_adapter_cpp", "rm_input_adapter", [
            *remaps, "-p", "imu_to_body_offset_xyz:=0.2,0,0",
            "-p", "sensor_pose_offset_xyz:=0.1,0,0",
        ])
        self.wait(lambda: all(p.get_subscription_count() for p in
                             (self.robot, self.velocity, self.sensor, self.cloud)))
        self.spin(0.2)

    def spin(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            assert all(p.poll() is None for p in self.processes), "A child node exited"
            self.executor.spin_once(timeout_sec=0.01)

    def wait(self, predicate, timeout=8.0, feed=None):
        deadline = time.monotonic() + timeout
        while not predicate() and time.monotonic() < deadline:
            if feed and time.monotonic() - self.last_feed >= 0.08:
                feed()
                self.last_feed = time.monotonic()
            self.spin(0.02)
        assert predicate(), "Timed out waiting for ROS messages"

    def wait_for_planner_odom(self):
        # Only the FSM's odometry callback emits this marker. A healthy adapter
        # or a map update alone can precede the FSM's first body pose.
        markers = []
        sub = self.node.create_subscription(Marker, "self_inflation", markers.append, 1)
        try:
            self.wait(lambda: bool(markers), feed=self.feed)
        finally:
            self.node.destroy_subscription(sub)

    def odom(self, child="base_link", stamp=None):
        msg = Odometry()
        msg.header.frame_id = "odom"
        msg.header.stamp = stamp or self.node.get_clock().now().to_msg()
        msg.child_frame_id = child
        msg.pose.pose.orientation.w = 1.0
        return msg

    def feed(self, position=0.0, speed=0.0, *, y=0.0, vy=0.0, ground=0.0):
        imu = self.odom()
        imu.pose.pose.position.x = position - 0.2
        imu.pose.pose.position.y = y
        imu.twist.twist.linear.x = speed
        imu.twist.twist.linear.y = vy
        imu.pose.pose.position.z = ground + 0.075
        robot = self.odom("base_footprint", imu.header.stamp)
        robot.pose.pose.position.x = position
        robot.pose.pose.position.y = y
        robot.pose.pose.position.z = ground + 0.075
        self.velocity.publish(imu)
        self.robot.publish(robot)
        self.sensor.publish(imu)
        points = [(4.0 * math.cos(i * math.pi / 90), 4.0 * math.sin(i * math.pi / 90), z)
                  for i in range(180) for z in (-0.4, 0.0, 0.075, 0.4, 0.7)]
        self.cloud.publish(create_cloud_xyz32(imu.header, points))

    def close(self):
        for process in self.processes:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
        for process in self.processes:
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=5)
        for log in self.logs:
            log.seek(0)
            print(log.read())
            log.close()
        self.executor.remove_node(self.node)
        self.executor.shutdown()
        self.node.destroy_node()
        self.context.shutdown()


@pytest.fixture
def driver(tmp_path):
    instance = Driver(tmp_path)
    try:
        yield instance
    finally:
        instance.close()


def test_super_lio_frames_velocity_and_cloud_pairing(driver):
    driver.adapter()
    imu = driver.odom()
    imu.pose.pose.position.x, imu.pose.pose.position.y, imu.pose.pose.position.z = 1.0, 2.0, 0.4
    imu.pose.pose.orientation.z = imu.pose.pose.orientation.w = math.sqrt(0.5)
    imu.twist.twist.linear.x, imu.twist.twist.linear.y, imu.twist.twist.linear.z = 0.8, 0.2, 0.1
    imu.twist.twist.angular.x, imu.twist.twist.angular.z = 1.0, 2.0
    driver.velocity.publish(imu)
    driver.spin(0.1)
    robot = driver.odom("base_footprint", imu.header.stamp)
    robot.pose.pose.position.x, robot.pose.pose.position.y = 1.0, 2.2
    driver.robot.publish(robot)
    driver.wait(lambda: bool(driver.bodies))
    body = driver.bodies[-1]
    assert body.child_frame_id == "base_footprint"
    assert body.pose.pose.position.y == pytest.approx(2.2)
    linear, angular = body.twist.twist.linear, body.twist.twist.angular
    # Yaw 90 degrees: angular (1,0,2) -> (0,1,2); w x r=(-0.4,0,0).
    assert (linear.x, linear.y, linear.z) == pytest.approx((0.4, 0.2, 0.1))
    assert (angular.x, angular.y, angular.z) == pytest.approx((0.0, 1.0, 2.0))

    # Cloud arrives before its same-stamp lidar pose; a different stamp cannot release it.
    cloud = create_cloud_xyz32(imu.header, [(3.0, 4.0, 0.5)] * 12)
    driver.cloud.publish(cloud)
    driver.spin(0.06)
    assert not driver.clouds
    older = driver.odom(stamp=imu.header.stamp)
    older.header = Header(frame_id="odom", stamp=rclpy.time.Time(
        nanoseconds=rclpy.time.Time.from_msg(imu.header.stamp).nanoseconds - 1_000_000).to_msg())
    driver.sensor.publish(older)
    driver.spin(0.06)
    assert not driver.clouds
    driver.sensor.publish(imu)
    driver.wait(lambda: bool(driver.clouds))
    sensor = driver.sensors[-1]
    assert sensor.header.stamp == cloud.header.stamp == driver.clouds[-1].header.stamp
    assert sensor.child_frame_id == "lidar_link"
    p = sensor.pose.pose.position
    assert (p.x, p.y, p.z) == pytest.approx((1.0, 2.1, 0.4))

    # The other arrival order also works, without any external TF publisher.
    imu = driver.odom()
    driver.sensor.publish(imu)
    driver.spin(0.05)
    count = len(driver.clouds)
    driver.cloud.publish(create_cloud_xyz32(imu.header, [(3.0, 4.0, 0.5)] * 12))
    driver.wait(lambda: len(driver.clouds) > count)
    assert driver.clouds[-1].header.frame_id == "odom"


@pytest.mark.parametrize("stall_planner", [False, True])
def test_super_lio_mode3_produces_control_commands(driver, stall_planner):
    driver.adapter()
    config = Path(get_package_share_directory("scan_planner")) / "config/sentry_planner.yaml"
    params = yaml.safe_load(config.read_text())["/sentry_scan/scan_planner_node"]["ros__parameters"]
    params.update({"fsm.navi_mode": 3, "grid_map.frame_id": "odom",
                   "visualization_frame_id": "odom", "grid_map.ground_height": -2.0,
                   "grid_map.body_height": 0.075, "grid_map.need_extrinsic": False,
                   "grid_map.strict_sensor_pairing": True})
    config = driver.directory / "planner.yaml"
    config.write_text(yaml.safe_dump({"/**": {"ros__parameters": params}}))
    driver.start("scan_planner", "scan_planner_node", ["--params-file", str(config)])
    driver.start("sentry_scan_adapter_cpp", "task_adapter")
    # Relative cmd_vel stays under this test's private namespace; no chassis topic is used.
    driver.start("scan_planner", "closed_loop_controller", [
        "-p", "yaw_candidate_enabled:=false", "-p", "require_planner_heartbeat:=true",
        "-p", "planner_heartbeat_timeout:=0.25"])
    trajectories, commands = [], []
    driver.node.create_subscription(Bspline, "planning/bspline", trajectories.append, 10)
    driver.node.create_subscription(Twist, "cmd_vel", commands.append, 20)
    path_pub = driver.node.create_publisher(ReferencePath, "task/path_in", 1)
    driver.wait_for_planner_odom()
    driver.wait(lambda: path_pub.get_subscription_count() and driver.health and
                driver.health[-1].status[0].level == DiagnosticStatus.OK, feed=driver.feed)
    path = NavPath()
    path.header.frame_id = "odom"
    path.header.stamp = driver.node.get_clock().now().to_msg()
    for x in (0.0, 0.6, 1.2, 2.0):
        pose = PoseStamped()
        pose.header = path.header
        pose.pose.position.x = x
        pose.pose.orientation.w = 1.0
        path.poses.append(pose)
    path_pub.publish(ReferencePath(type=ReferencePath.NORMAL, mission_id=101, path=path))
    driver.wait(lambda: trajectories and any(abs(c.linear.x) > 0.01 for c in commands),
                feed=driver.feed)
    assert all(c.angular.z == 0.0 and c.linear.z == 0.0 for c in commands)
    if stall_planner:
        planner = driver.processes[1]
        os.kill(planner.pid, signal.SIGSTOP)
        try:
            # The adapter and odometry stay healthy while the planner executor is frozen.
            for _ in range(6):
                driver.feed()
                driver.spin(0.08)
            commands.clear()
            driver.feed()
            driver.spin(0.1)
            assert commands and all(c.linear.x == c.linear.y == c.angular.z == 0.0 for c in commands)
            assert driver.health[-1].status[0].level == DiagnosticStatus.OK
        finally:
            os.kill(planner.pid, signal.SIGCONT)


def test_unpaired_cloud_expires_and_new_pair_recovers(driver):
    driver.adapter()
    imu = driver.odom()
    driver.cloud.publish(create_cloud_xyz32(imu.header, [(3.0, 4.0, 0.5)] * 12))
    driver.spin(0.65)
    assert not driver.clouds
    driver.sensor.publish(imu)
    driver.spin(0.05)
    assert not driver.clouds
    fresh = driver.odom()
    driver.sensor.publish(fresh)
    driver.cloud.publish(create_cloud_xyz32(fresh.header, [(3.0, 4.0, 0.5)] * 12))
    driver.wait(lambda: bool(driver.clouds))
    assert driver.clouds[-1].header.stamp == fresh.header.stamp

    # A dropped old pair must not reset the stream after newer valid pairs have arrived.
    missing = driver.odom()
    driver.cloud.publish(create_cloud_xyz32(missing.header, [(3.0, 4.0, 0.5)] * 12))
    for _ in range(15):
        driver.feed()
        driver.spin(0.08)
    assert driver.health[-1].status[0].level == DiagnosticStatus.OK
