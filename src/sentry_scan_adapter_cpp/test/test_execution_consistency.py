"""Isolated planner/controller regressions. All topics stay in the driver's namespace."""
from pathlib import Path
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path as NavPath
import pytest
from scan_planner_msgs.msg import Bspline, ExecutionStatus, ReferencePath, TaskAuthorization
from std_msgs.msg import Header
import yaml

from test_mode3_reference_tracking import sample_bspline
from test_super_lio_inputs import Driver


@pytest.mark.parametrize("mode,mission_updates", [(1, False), (2, False), (3, False), (3, True)])
def test_execution_consistency(tmp_path, mode, mission_updates):
    d = Driver(tmp_path)
    curves, statuses, commands, grants, updates = [], [], [], [], []
    try:
        d.adapter()
        for kind, topic, out in [
            (Bspline, "planning/bspline", curves),
            (ExecutionStatus, "planning/execution_status", statuses),
            (Twist, "cmd_vel", commands),
            (TaskAuthorization, "planning/task_active", grants),
            (Header, "grid_map/cloud_update", updates),
        ]:
            d.node.create_subscription(kind, topic, out.append, 30)
        goal = d.node.create_publisher(PoseStamped, "move_base_simple/goal", 1)
        route = d.node.create_publisher(ReferencePath, "initial_path", 1)
        config = Path(get_package_share_directory("scan_planner")) / "config"
        for exe, filename in [("scan_planner_node", "sentry_planner.yaml"),
                              ("closed_loop_controller", "sentry_controllers.yaml")]:
            params = yaml.safe_load((config / filename).read_text())[
                "/sentry_scan/" + exe]["ros__parameters"]
            if exe == "scan_planner_node":
                params.update({"fsm.navi_mode": mode, "grid_map.frame_id": "odom",
                               "grid_map.body_height": 0.075, "grid_map.strict_sensor_pairing": True})
                if mission_updates:
                    params["manager.reference_path_tracking"] = False
                if mode == 2:
                    params["fsm.waypoints"] = [0.6, 0.0, 0.075, 1.4, 0.0, 0.075]
            else:
                params["yaw_candidate_enabled"] = False
            cfg = tmp_path / filename
            cfg.write_text(yaml.safe_dump({"/**": {"ros__parameters": params}}))
            args = ["--params-file", str(cfg)]
            if mission_updates and exe == "scan_planner_node":
                args.extend(["--log-level", "debug"])
            d.start("scan_planner", exe, args)

        def pose(x):
            msg = PoseStamped()
            msg.header.frame_id = "odom"
            msg.header.stamp = d.node.get_clock().now().to_msg()
            msg.pose.position.x = x
            msg.pose.orientation.w = 1.0
            return msg

        def spin(seconds, position=0.0):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                d.feed(position)
                d.spin(0.04)

        d.wait_for_planner_odom()
        d.wait(lambda: updates and commands, feed=d.feed)
        if mode == 3:
            d.wait(lambda: route.get_subscription_count(), feed=d.feed)
            if mission_updates:
                # Full paths from the latest body position to a fixed endpoint.
                def update(start, end, mission=101):
                    path = NavPath(header=pose(start).header, poses=[pose(start), pose(end)])
                    route.publish(ReferencePath(mission_id=mission, path=path))
                    return path

                update(0.0, 3.0, mission=0)
                spin(0.15)
                assert not curves
                first_path = update(0.0, 3.0)
                d.wait(lambda: curves and commands[-1].linear.x > 0.12, feed=d.feed)
                task = curves[-1].task_id
                grants.clear()
                x = speed = 0.0
                previous = time.monotonic()
                start = previous
                samples = []
                for i in range(1, 7):
                    while time.monotonic() < start + i * 0.5:
                        now = time.monotonic()
                        dt, previous = now - previous, now
                        samples.append(commands[-1].linear.x)
                        speed += (samples[-1] - speed) * min(1.0, dt / 0.1)
                        x += speed * dt
                        d.feed(x, speed)
                        d.spin(0.02)
                    update(x, 3.0)
                    d.wait(lambda: curves[-1].reference_version == i + 1,
                           feed=lambda: d.feed(x, speed))
                    assert curves[-1].task_id == task
                assert not any(not g.active for g in grants)
                assert min(samples) > 0.05
                planner_log = (tmp_path / "scan_planner_node.log").read_text()
                assert "Mode 3 fresh initialization, handoff=trajectory" in planner_log
                assert "Reusing local trajectory prefix" not in planner_log

                # A revised route within this mission need not contain the old endpoint.
                update(x, 2.5)
                d.wait(lambda: curves[-1].reference_version == 8, feed=lambda: d.feed(x, speed))
                assert curves[-1].task_id == task
                assert curves[-1].target.x == pytest.approx(2.5)
                # A new mission must revoke even with identical geometry.
                update(x, 2.5, mission=102)
                d.wait(lambda: curves[-1].task_id > task and
                       any(not g.active and g.task_id == task for g in grants),
                       feed=lambda: d.feed(x))
                next_task = curves[-1].task_id
                update(x, x - 1.0, mission=101)
                spin(0.15, x)
                route.publish(ReferencePath(mission_id=102, path=first_path))
                spin(0.15, x)
                assert curves[-1].task_id == next_task and curves[-1].reference_version == 9
                update(x, x - 1.0, mission=103)
                d.wait(lambda: curves[-1].task_id > next_task and commands[-1].linear.x < -0.05,
                       feed=lambda: d.feed(x))
                return
            for i in range(8):
                path = NavPath(header=pose(0.0).header, poses=[pose(0.8*k) for k in range(6)])
                route.publish(ReferencePath(mission_id=101, path=path))
                spin(0.5)
                assert len(curves) == i + 1
                assert curves[-1].task_id == curves[0].task_id
                assert curves[-1].reference_version == i + 1
                assert abs(sample_bspline(curves[-1], 2)[0, 0]) <= 0.151
            # Release the held chassis. Follow a new goal using a simple delayed
            # velocity response, still refreshing NORMAL at 2 Hz.
            x = speed = 0.0
            previous = next_route = time.monotonic()
            deadline = previous + 15.0
            while time.monotonic() < deadline:
                now = time.monotonic()
                dt, previous = min(now - previous, 0.1), now
                speed += (commands[-1].linear.x - speed) * min(1.0, dt / 0.1)
                x += speed * dt
                d.feed(x, speed)
                if now >= next_route:
                    path = NavPath(header=pose(x).header, poses=[pose(x), pose(1.8)])
                    route.publish(ReferencePath(mission_id=102, path=path))
                    next_route = now + 0.5
                d.spin(0.02)
                if x > 1.65 and abs(speed) < 0.1 and grants and not grants[-1].active:
                    break
            assert abs(x - 1.8) < 0.15, (x, speed)
            assert abs(speed) < 0.1 and not grants[-1].active
            assert max(abs(cmd.linear.x) for cmd in commands) <= 0.500001
            # No revival by a late refresh after arrival, even with a fresh stamp.
            count = len(curves)
            path = NavPath(header=pose(x).header, poses=[pose(x), pose(3.0)])
            route.publish(ReferencePath(mission_id=102, path=path))
            spin(0.25, x)
            assert len(curves) == count and not grants[-1].active
            return

        if mode == 2:
            # A stationary chassis must not advance to waypoint two on time alone.
            d.wait(lambda: len(curves) >= 2, feed=d.feed)
            assert all(c.target.x == pytest.approx(0.6) for c in curves)
            d.wait(lambda: curves[-1].target.x > 1.0, feed=lambda: d.feed(0.6))
            return

        d.wait(lambda: goal.get_subscription_count(), feed=d.feed)
        goal.publish(pose(0.8))
        d.wait(lambda: curves and commands[-1].linear.x > 0.05, feed=d.feed)
        goal.publish(pose(-0.18))
        d.wait(lambda: len(curves) >= 2 and commands[-1].linear.x < -0.05, feed=d.feed)
        assert curves[1].task_id > curves[0].task_id
        assert curves[1].target.x == pytest.approx(-0.18)
        assert any(not g.active and g.task_id == curves[0].task_id for g in grants)
        # Expiration without progress triggers a new plan, never a false arrival.
        d.wait(lambda: len(curves) >= 3, feed=d.feed)
        assert not any(s.state == ExecutionStatus.REACHED for s in statuses)
        assert curves[2].target.x == pytest.approx(-0.18)
        d.wait(lambda: any(s.state == ExecutionStatus.REACHED for s in statuses)
               and grants and not grants[-1].active, feed=lambda: d.feed(-0.18))
        count = len(curves)
        spin(0.3)
        assert len(curves) == count
        assert all(c.linear.x == c.linear.y == 0.0 for c in commands[-10:])
        goal.publish(pose(0.1))
        spin(0.25)
        assert len(curves) == count
    finally:
        d.close()
