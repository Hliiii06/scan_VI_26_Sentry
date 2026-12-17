"""Mode3 must follow its global reference in free space and still detour around obstacles."""

from pathlib import Path
import math
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path as NavPath
import numpy as np
import pytest
from rclpy.qos import qos_profile_sensor_data
from scan_planner_msgs.msg import Bspline, ReferencePath
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from visualization_msgs.msg import Marker
import yaml

from test_super_lio_inputs import Driver


def sample_bspline(message, count=201):
    """Evaluate the published spline independently of the planner's C++ implementation."""
    degree = message.order
    controls = np.array([(p.x, p.y, p.z) for p in message.pos_pts])
    knots = np.array(message.knots)
    output = []
    for t in np.linspace(knots[degree], knots[-degree - 1], count):
        span = min(len(controls) - 1, max(degree, np.searchsorted(knots, t, side="right") - 1))
        work = controls[span - degree:span + 1].copy()
        for level in range(1, degree + 1):
            for j in range(degree, level - 1, -1):
                index = span - degree + j
                alpha = (t - knots[index]) / (knots[index + degree - level + 1] - knots[index])
                work[j] = (1 - alpha) * work[j - 1] + alpha * work[j]
        output.append(work[degree])
    return np.array(output)


def distances_to_polyline(points, reference):
    starts = reference[:-1, :2]
    segments = reference[1:, :2] - starts
    lengths2 = np.sum(segments * segments, axis=1)
    valid = lengths2 > 1e-12
    starts, segments, lengths2 = starts[valid], segments[valid], lengths2[valid]
    delta = points[:, None, :2] - starts[None, :, :]
    ratios = np.clip(np.sum(delta * segments[None, :, :], axis=2) / lengths2, 0, 1)
    projections = starts[None, :, :] + ratios[:, :, None] * segments[None, :, :]
    return np.min(np.linalg.norm(points[:, None, :2] - projections, axis=2), axis=1)


def plan_reference(tmp_path, with_obstacle, reference_tracking=True, weight=None):
    tmp_path.mkdir(parents=True, exist_ok=True)
    driver = Driver(tmp_path)
    trajectories, global_markers, occupancy = [], [], []
    try:
        driver.adapter()
        driver.node.create_subscription(Bspline, "planning/bspline", trajectories.append, 10)
        driver.node.create_subscription(Marker, "global_list", global_markers.append, 10)
        from sensor_msgs.msg import PointCloud2
        driver.node.create_subscription(PointCloud2, "grid_map/occupancy", occupancy.append,
                                        qos_profile_sensor_data)
        path_pub = driver.node.create_publisher(ReferencePath, "initial_path", 1)
        source = Path(get_package_share_directory("scan_planner")) / "config/sentry_planner.yaml"
        params = yaml.safe_load(source.read_text())["/sentry_scan/scan_planner_node"]["ros__parameters"]
        params.update({"fsm.navi_mode": 3, "grid_map.frame_id": "odom",
                       "manager.reference_path_tracking": reference_tracking,
                       # Keep the corner inside one horizon for a controlled on/off comparison.
                       "fsm.planning_horizon": 3.5, "manager.planning_horizon": 3.5,
                       "visualization_frame_id": "odom", "grid_map.ground_height": -2.0,
                       "grid_map.body_height": 0.075, "grid_map.need_extrinsic": False,
                       "grid_map.strict_sensor_pairing": True,
                       "grid_map.sliding_map_size_x": 8.0,
                       "grid_map.sliding_map_size_y": 8.0})
        if weight is not None:
            params["optimization.lambda_reference_path"] = weight
        config = tmp_path / "planner.yaml"
        config.write_text(yaml.safe_dump({"/**": {"ros__parameters": params}}))
        driver.start("scan_planner", "scan_planner_node", ["--params-file", str(config)])

        def feed():
            imu = driver.odom()
            imu.pose.pose.position.x = -0.2
            imu.pose.pose.position.z = 0.075
            robot = driver.odom("base_footprint", imu.header.stamp)
            robot.pose.pose.position.z = 0.075
            driver.velocity.publish(imu)
            driver.robot.publish(robot)
            driver.sensor.publish(imu)
            points = [(4 * math.cos(i * math.pi / 90), 4 * math.sin(i * math.pi / 90), z)
                      for i in range(180) for z in (-0.4, 0.0, 0.075, 0.4, 0.7)]
            if with_obstacle:
                points += [(1.0, 0.0, 0.075)] * 30
            driver.cloud.publish(create_cloud_xyz32(imu.header, points))

        driver.wait(lambda: path_pub.get_subscription_count() and occupancy, feed=feed)
        # Populate the obstacle layer before the first planning request.
        for _ in range(6):
            feed()
            driver.spin(0.08)
        path = NavPath()
        path.header.frame_id = "odom"
        path.header.stamp = driver.node.get_clock().now().to_msg()
        route = [(0, 0), (0.6, 0), (1.2, 0), (1.8, 0)]
        if with_obstacle:
            route += [(2.4, 0)]
        else:
            route += [(1.8, 0.6), (1.8, 1.2)]
        for x, y in route:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        path_pub.publish(ReferencePath(type=ReferencePath.NORMAL, mission_id=101, path=path))
        driver.wait(lambda: trajectories and any(m.id == 0 and m.points for m in global_markers),
                    timeout=12.0, feed=feed)
        curve = sample_bspline(trajectories[0])
        assert np.linalg.norm(curve[-1] - curve[0]) > 1.0, "Expected a moving trajectory, not a stop"
        reference = next(m for m in global_markers if m.id == 0 and m.points)
        reference = np.array([(p.x, p.y, p.z) for p in reference.points])
        deviations = distances_to_polyline(curve, reference)
        duration = trajectories[0].knots[-4] - trajectories[0].knots[3]
        mean_speed = np.linalg.norm(np.diff(curve, axis=0), axis=1).sum() / duration
        print(f"tracking={reference_tracking}, obstacle={with_obstacle}: "
              f"mean deviation={deviations.mean():.4f} m, max deviation={deviations.max():.4f} m, "
              f"duration={duration:.3f} s, mean speed={mean_speed:.3f} m/s")
        return curve, reference
    finally:
        driver.close()


@pytest.mark.parametrize("with_obstacle", [False, True])
def test_mode3_tracks_reference_and_allows_detour(tmp_path, with_obstacle):
    curve, reference = plan_reference(tmp_path, with_obstacle)
    deviations = distances_to_polyline(curve, reference)
    if with_obstacle:
        clearance = np.min(np.linalg.norm(curve[:, :2] - (1.025, 0.025), axis=1))
        print(f"minimum clearance to occupied voxel center={clearance:.4f} m")
        assert clearance > 0.26, "Reference fitting must allow a collision-free detour"
        assert np.max(np.abs(curve[:, 1])) > 0.24
    else:
        assert deviations.mean() < 0.07, "Local trajectory cuts away from the global reference"
        assert deviations.max() < 0.18, "Local trajectory forms an excessive corner-cutting arc"


def test_soft_cost_without_reference_initialization(tmp_path):
    free, reference = plan_reference(tmp_path / "free", False, False, weight=0.0)
    soft, same_reference = plan_reference(tmp_path / "soft", False, False, weight=0.1)
    assert np.allclose(reference, same_reference)
    assert distances_to_polyline(soft, reference).mean() < 0.7 * distances_to_polyline(free, reference).mean()
    detour, _ = plan_reference(tmp_path / "obstacle", True, False, weight=0.1)
    assert np.min(np.linalg.norm(detour[:, :2] - (1.025, 0.025), axis=1)) > 0.26
    assert np.max(np.abs(detour[:, 1])) > 0.24


def test_reference_switch_changes_planning_on_the_same_corner(tmp_path):
    legacy, legacy_reference = plan_reference(tmp_path / "legacy", False, False, weight=0.0)
    tracking, tracking_reference = plan_reference(tmp_path / "tracking", False, True, weight=0.0)
    assert np.allclose(legacy_reference, tracking_reference), "The global route must stay the same"
    legacy_error = distances_to_polyline(legacy, legacy_reference)
    tracking_error = distances_to_polyline(tracking, tracking_reference)
    assert legacy_error.mean() > tracking_error.mean() + 0.1
    assert legacy_error.max() > tracking_error.max() + 0.2


@pytest.mark.parametrize("degrees,spacing,start_x", [(90, 0.1, 2.0), (35, 4.0, 2.0), (90, 0.1, 1.2)])
def test_repeated_turn_into_slope(tmp_path, degrees, spacing, start_x):
    """Follow -X, turn uphill, and replan from measured XY to the same endpoint."""
    driver = Driver(tmp_path)
    commands, updates = [], []
    direction = np.array([-math.cos(math.radians(degrees)), math.sin(math.radians(degrees))])
    normal = np.array([direction[1], -direction[0]])
    position, speed = np.array([start_x, 0.0]), np.zeros(2)
    try:
        driver.adapter()
        driver.node.create_subscription(Twist, "cmd_vel", commands.append, 30)
        driver.node.create_subscription(Header, "grid_map/cloud_update", updates.append, 10)
        route = driver.node.create_publisher(ReferencePath, "initial_path", 1)
        config = Path(get_package_share_directory("scan_planner")) / "config"
        for exe, filename in [("scan_planner_node", "sentry_planner.yaml"),
                              ("closed_loop_controller", "sentry_controllers.yaml")]:
            params = yaml.safe_load((config / filename).read_text())[
                "/sentry_scan/" + exe]["ros__parameters"]
            if exe == "scan_planner_node":
                params.update({"fsm.navi_mode": 3, "manager.reference_path_tracking": False,
                               "grid_map.frame_id": "odom", "grid_map.ground_height": -2.0,
                               "grid_map.body_height": 0.075, "grid_map.strict_sensor_pairing": True})
            else:
                params["yaw_candidate_enabled"] = False
            cfg = tmp_path / filename
            cfg.write_text(yaml.safe_dump({"/**": {"ros__parameters": params}}))
            driver.start("scan_planner", exe, ["--params-file", str(cfg)])

        def ground(y):
            return 0.15 * max(0., y)

        def feed():
            driver.feed(position[0], speed[0], y=position[1], vy=speed[1], ground=ground(position[1]))

        def refresh():
            path = NavPath(header=Header(frame_id="odom", stamp=driver.node.get_clock().now().to_msg()))
            join = np.zeros(2) if position[0] > 0.025 and position[1] < 0.15 else (
                direction * max(0.05, position @ direction + 0.25))
            goal = 3.0 * direction
            for a, b in [(position, join), (join, goal)]:
                for x, y in np.linspace(a, b, math.ceil(np.linalg.norm(b - a) / spacing), endpoint=False):
                    pose = PoseStamped(header=path.header)
                    pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = x, y, ground(y)
                    path.poses.append(pose)
            end = PoseStamped(header=path.header)
            end.pose.position.x, end.pose.position.y, end.pose.position.z = *goal, ground(goal[1])
            path.poses.append(end)
            route.publish(ReferencePath(mission_id=101, path=path))

        driver.wait(lambda: updates and commands and route.get_subscription_count()
                    and len(driver.bodies) > 3, feed=feed)
        previous = next_refresh = time.monotonic()
        deadline = previous + 15.0
        track = []
        while position @ direction < 0.9 and time.monotonic() < deadline:
            now = time.monotonic()
            dt, previous = now - previous, now
            cmd = commands[-1].linear
            speed += (np.array([cmd.x, cmd.y]) - speed) * min(1.0, dt / 0.12)
            position += speed * dt
            track.append((position[1], position @ normal))
            feed()
            if now >= next_refresh:
                refresh()
                next_refresh += 0.5
            driver.spin(0.02)
        y, lateral = np.array(track).T
        assert position @ direction >= 0.9
        assert y.min() > -0.08, "Swung outside the incoming leg"
        assert np.minimum(y, lateral).max() < 0.18, "Cut too far inside the bend"
        assert lateral.min() > -0.08, "Overshot the outgoing line"
    finally:
        driver.close()
