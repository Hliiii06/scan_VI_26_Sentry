"""Verify that the C++ route publisher waits for odometry and refreshes a single mission."""

import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from nav_msgs.msg import Odometry
from scan_planner_msgs.msg import ReferencePath
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
)


@pytest.mark.launch_test
def generate_test_description():
    publisher = launch_ros.actions.Node(
        package="sentry_scan_adapter_cpp",
        executable="reference_path_publisher",
        name="reference_path_publisher",
        parameters=[
            {
                "frame_id": "world",
                "publish_delay_sec": 0.1,
                "publish_period_sec": 0.2,
                "waypoints": [0.0, 0.0, 0.0, 1.0, 0.0, 0.5],
            }
        ],
        output="screen",
    )
    return (
        launch.LaunchDescription(
            [
                publisher,
                launch_testing.actions.ReadyToTest(),
                launch.actions.TimerAction(
                    period=5.0,
                    actions=[launch.actions.Shutdown(reason="publisher test complete")],
                ),
            ]
        ),
        {"publisher": publisher},
    )


class TestReferencePathPublisher(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.context = rclpy.context.Context()
        rclpy.init(context=cls.context)

    @classmethod
    def tearDownClass(cls):
        cls.context.shutdown()

    def test_waits_for_odom_and_refreshes_one_mission(self, proc_info, publisher):
        proc_info.assertWaitForStartup(process=publisher, timeout=10)
        node = rclpy.create_node(
            "reference_path_publisher_test", context=self.context
        )
        received = []
        path_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        subscription = node.create_subscription(
            ReferencePath, "initial_path", received.append, path_qos
        )
        odom_publisher = node.create_publisher(
            Odometry, "body_pose", 10
        )
        executor = SingleThreadedExecutor(context=self.context)
        executor.add_node(node)
        try:
            deadline = time.monotonic() + 0.4
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.05)
            self.assertEqual(received, [])

            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline and not received:
                odom_publisher.publish(Odometry())
                executor.spin_once(timeout_sec=0.05)
            self.assertGreaterEqual(len(received), 1)
            self.assertGreater(received[0].mission_id, 0)
            self.assertEqual(len(received[0].path.poses), 2)
            self.assertEqual(received[0].path.header.frame_id, "world")
            self.assertAlmostEqual(received[0].path.poses[-1].pose.position.x, 1.0)
            self.assertAlmostEqual(received[0].path.poses[-1].pose.position.z, 0.5)

            deadline = time.monotonic() + 0.5
            while time.monotonic() < deadline:
                odom_publisher.publish(Odometry())
                executor.spin_once(timeout_sec=0.05)
            self.assertGreaterEqual(len(received), 2)
            self.assertTrue(all(msg.mission_id == received[0].mission_id for msg in received))
            self.assertTrue(all(msg.type == ReferencePath.NORMAL for msg in received))
            self.assertNotEqual(received[0].path.header.stamp, received[-1].path.header.stamp)
            self.assertEqual(received[0].path.poses[0].header, received[0].path.header)
            self.assertEqual(received[0].path.poses[0].pose.orientation.w, 1.0)
        finally:
            executor.remove_node(node)
            executor.shutdown()
            node.destroy_subscription(subscription)
            node.destroy_publisher(odom_publisher)
            node.destroy_node()
