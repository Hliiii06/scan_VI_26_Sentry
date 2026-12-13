"""A completed trajectory must not pull the robot back after a manual displacement."""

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
from scan_planner_msgs.msg import Bspline, ExecutionStatus, TaskAuthorization


def test_completed_trajectory_stays_stopped_until_new_trajectory(tmp_path):
    namespace = f"controller_completion_{os.getpid()}_{time.monotonic_ns()}"
    context = rclpy.context.Context()
    rclpy.init(context=context)
    node = rclpy.create_node("driver", namespace=namespace, context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    commands, statuses = [], []
    node.create_subscription(ExecutionStatus, "planning/execution_status", statuses.append, 30)
    node.create_subscription(Twist, "cmd_vel", commands.append, 30)
    odom_pub = node.create_publisher(Odometry, "body_pose", 10)
    trajectory_pub = node.create_publisher(Bspline, "planning/bspline", 10)
    authorization_pub = node.create_publisher(
        TaskAuthorization, "planning/task_active",
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    position = 0.0
    log = (tmp_path / "controller.log").open("w+")
    process = subprocess.Popen(
        [str(Path(get_package_prefix("scan_planner")) / "lib/scan_planner/closed_loop_controller"),
         "--ros-args", "-r", f"__ns:=/{namespace}",
         "-p", "yaw_candidate_enabled:=false", "-p", "start_time_align_limit:=5.0"],
        stdout=log, stderr=subprocess.STDOUT,
        env={**os.environ, "ROS_LOG_DIR": str(tmp_path / "ros_logs")},
    )

    def spin(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            assert process.poll() is None, "Controller exited"
            odom = Odometry()
            odom.header.stamp = node.get_clock().now().to_msg()
            odom.header.frame_id = "odom"
            odom.child_frame_id = "base_footprint"
            odom.pose.pose.position.x = position
            odom.pose.pose.orientation.w = 1.0
            odom_pub.publish(odom)
            executor.spin_once(timeout_sec=0.01)

    def wait(predicate, timeout=5.0):
        deadline = time.monotonic() + timeout
        while not predicate() and time.monotonic() < deadline:
            spin(0.02)
        assert predicate(), "Timed out waiting for controller output"

    def send_trajectory(target, task_id):
        authorization = TaskAuthorization()
        authorization.header.stamp = node.get_clock().now().to_msg()
        authorization.active = True
        authorization.task_id = task_id
        authorization_pub.publish(authorization)
        trajectory = Bspline()
        trajectory.order = 3
        trajectory.traj_id = task_id
        trajectory.task_id = task_id
        trajectory.final_segment = True
        trajectory.target = Point(x=target)
        trajectory.start_time = node.get_clock().now().to_msg()
        trajectory.pos_pts = [Point(x=target) for _ in range(6)]
        trajectory.knots = [0.2 * (i - 3) for i in range(10)]
        trajectory_pub.publish(trajectory)
        return trajectory

    def stopped():
        return commands and all(
            c.linear.x == c.linear.y == c.linear.z == c.angular.z == 0.0
            for c in commands)

    try:
        wait(lambda: odom_pub.get_subscription_count() and
             trajectory_pub.get_subscription_count() and
             authorization_pub.get_subscription_count())
        spin(0.2)
        old_trajectory = send_trajectory(1.0, 1)
        wait(lambda: any(c.linear.x > 0.1 for c in commands))

        # Expiration requests a new plan. It cannot complete a stationary robot.
        spin(0.7)
        commands.clear()
        spin(0.1)
        assert stopped()
        assert statuses[-1].state == ExecutionStatus.EXPIRED
        assert statuses[-1].goal_distance == 1.0
        position = 1.0
        spin(0.05)
        old_trajectory.traj_id += 1
        old_trajectory.start_time = node.get_clock().now().to_msg()
        trajectory_pub.publish(old_trajectory)
        wait(lambda: statuses[-1].state == ExecutionStatus.REACHED)
        spin(0.15)
        commands.clear()
        spin(0.1)
        assert stopped(), "Controller did not stop after reaching the endpoint"

        # No new Path/trajectory is sent: manual movement must not reactivate the old goal.
        position = 0.0
        spin(0.1)
        commands.clear()
        spin(0.15)
        assert stopped(), "Completed trajectory pulls the robot back to its old endpoint"

        # A delayed repeat of the completed B-spline must also remain inactive.
        trajectory_pub.publish(old_trajectory)
        spin(0.1)
        commands.clear()
        spin(0.1)
        assert stopped(), "Replayed completed trajectory was accepted"

        # Completion must allow a genuinely new trajectory with a later start time.
        commands.clear()
        send_trajectory(2.0, 2)
        wait(lambda: any(c.linear.x > 0.1 for c in commands))
        # A recovery revocation also invalidates old in-flight splines after reauthorization.
        revoked = TaskAuthorization(active=False, task_id=2)
        revoked.header.stamp = node.get_clock().now().to_msg()
        authorization_pub.publish(revoked)
        spin(0.1)
        commands.clear()
        grant = TaskAuthorization(active=True, task_id=3)
        grant.header.stamp = node.get_clock().now().to_msg()
        authorization_pub.publish(grant)
        old_trajectory.start_time = node.get_clock().now().to_msg()
        trajectory_pub.publish(old_trajectory)
        spin(0.15)
        assert stopped(), "Pre-stop packet drove the robot before the new recovery spline arrived"
        send_trajectory(-1.0, 4)
        wait(lambda: any(c.linear.x < -0.1 for c in commands))
        # Fresh start time relative to completed trajectory, but older than the revocation.
        old_trajectory.task_id = 4
        old_trajectory.traj_id = 5
        old_trajectory.start_time = revoked.header.stamp
        trajectory_pub.publish(old_trajectory)
        spin(0.1)
        commands.clear()
        spin(0.1)
        assert commands and all(c.linear.x < -0.1 for c in commands)
        # A curve can overtake its grant on the other DDS topic.
        old_trajectory.task_id = 5
        old_trajectory.start_time = node.get_clock().now().to_msg()
        trajectory_pub.publish(old_trajectory)
        spin(0.05)
        assert commands[-1].linear.x < 0.0
        grant.task_id = 5
        grant.header.stamp = node.get_clock().now().to_msg()
        authorization_pub.publish(grant)
        wait(lambda: commands[-1].linear.x > 0.05)
        assert statuses[-1].task_id == 5
        # A planner restart revokes the last active spline and starts a new ID sequence.
        startup = TaskAuthorization(active=False, task_id=0)
        startup.header.stamp = node.get_clock().now().to_msg()
        authorization_pub.publish(startup)
        spin(0.05)
        assert commands[-1].linear.x == 0.0
        authorization_pub.publish(grant)  # old epoch
        send_trajectory(-1.0, 1)
        wait(lambda: commands[-1].linear.x < -0.05)
        assert statuses[-1].task_id == 1
    finally:
        if process.poll() is None:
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
