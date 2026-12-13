"""Fresh odometry must not keep a stale planner trajectory driving the chassis."""

import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Point, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from scan_planner_msgs.msg import Bspline, TaskAuthorization
from std_msgs.msg import Bool


def test_stale_planner_stops_and_does_not_resume_old_trajectory(tmp_path):
    context = rclpy.context.Context()
    rclpy.init(context=context)
    namespace = f"heartbeat_test_{os.getpid()}_{time.monotonic_ns()}"
    node = rclpy.create_node("driver", namespace=namespace, context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    commands = []
    node.create_subscription(Twist, "cmd_vel", commands.append, 30)
    odom_pub = node.create_publisher(Odometry, "body_pose", 10)
    heartbeat_pub = node.create_publisher(Bool, "planning/heartbeat", 10)
    trajectory_pub = node.create_publisher(Bspline, "planning/bspline", 10)
    task_pub = node.create_publisher(TaskAuthorization, "planning/task_active",
                                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    heartbeat_enabled = True
    log = (tmp_path / "controller.log").open("w+")
    process = subprocess.Popen([
        str(Path(get_package_prefix("scan_planner")) / "lib/scan_planner/closed_loop_controller"),
        "--ros-args", "-r", f"__ns:=/{namespace}", "-p", "require_planner_heartbeat:=true",
        "-p", "planner_heartbeat_timeout:=0.2", "-p", "yaw_candidate_enabled:=false"],
        stdout=log, stderr=subprocess.STDOUT,
        env={**os.environ, "ROS_LOG_DIR": str(tmp_path / "ros_logs")})

    def spin(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            assert process.poll() is None, "Controller exited"
            odom = Odometry()
            odom.header.stamp = node.get_clock().now().to_msg()
            odom.header.frame_id = "odom"
            odom.pose.pose.orientation.w = 1.0
            odom_pub.publish(odom)
            if heartbeat_enabled:
                heartbeat_pub.publish(Bool(data=True))
            executor.spin_once(timeout_sec=0.01)

    def wait(predicate):
        deadline = time.monotonic() + 5.0
        while not predicate() and time.monotonic() < deadline:
            spin(0.02)
        assert predicate(), "Timed out waiting for controller"

    def send_trajectory():
        task = TaskAuthorization()
        task.active, task.task_id = True, 1
        task_pub.publish(task)
        curve = Bspline()
        curve.order = 3
        curve.task_id = 1
        curve.traj_id = len(commands) + 1
        curve.start_time = node.get_clock().now().to_msg()
        curve.pos_pts = [Point(x=1.0) for _ in range(6)]
        curve.knots = [0.1 * (i - 3) for i in range(10)]
        trajectory_pub.publish(curve)

    def stopped():
        return commands and all(c.linear.x == c.linear.y == c.angular.z == 0.0 for c in commands)

    try:
        wait(lambda: all(p.get_subscription_count() for p in
                         (odom_pub, heartbeat_pub, trajectory_pub, task_pub)))
        spin(0.1)
        send_trajectory()
        wait(lambda: any(c.linear.x > 0.1 for c in commands))
        heartbeat_enabled = False
        spin(0.35)  # Odometry continues throughout the planner outage.
        commands.clear()
        spin(0.1)
        assert stopped(), "Old trajectory still drives after planner heartbeat expires"
        heartbeat_enabled = True
        commands.clear()
        spin(0.15)
        assert stopped(), "A recovered heartbeat must not reactivate the old trajectory"
        send_trajectory()
        wait(lambda: any(c.linear.x > 0.1 for c in commands))
    finally:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)
        log.seek(0)
        print(log.read())
        log.close()
        executor.remove_node(node)
        executor.shutdown()
        node.destroy_node()
        context.shutdown()
