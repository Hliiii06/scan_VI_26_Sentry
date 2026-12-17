"""A YAML false value must survive launch unless the caller explicitly overrides it."""

import importlib.util
from pathlib import Path
from unittest.mock import patch

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
import pytest
import yaml


@pytest.mark.parametrize("yaml_value", [False, True])
@pytest.mark.parametrize("launch_value", [None, "false", "true"])
def test_yaml_and_explicit_launch_override(tmp_path, monkeypatch, yaml_value, launch_value):
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "logs"))
    package = Path(__file__).resolve().parents[1]
    workspace_src = package.parent
    spec = importlib.util.spec_from_file_location(
        "sentry_launch", package / "launch/sentry_scan.launch.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    config_dir = tmp_path / "config"
    config_dir.mkdir()
    planner = yaml.safe_load((workspace_src / "planner/plan_manage/config/sentry_planner.yaml").read_text())
    planner["/sentry_scan/scan_planner_node"]["ros__parameters"][
        "manager.reference_path_tracking"] = yaml_value
    parameters = planner["/sentry_scan/scan_planner_node"]["ros__parameters"]
    parameters.update({"optimization.lambda_reference_path": 0.07, "manager.max_vel": 0.8, "manager.max_acc": 0.4,
                       "fsm.finish_dist": 0.12, "fsm.finish_speed": 0.07})
    (config_dir / "sentry_planner.yaml").write_text(yaml.safe_dump(planner))
    (config_dir / "sentry_controllers.yaml").write_text(
        (workspace_src / "planner/plan_manage/config/sentry_controllers.yaml").read_text())

    context = LaunchContext()
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    if launch_value is not None:
        context.launch_configurations["reference_path_tracking"] = launch_value

    def share_directory(name):
        return str(tmp_path if name == "scan_planner" else package)

    # Construct the launch actions without executing nodes or connecting to vehicle topics.
    with patch.object(module, "get_package_share_directory", side_effect=share_directory), \
            patch.object(module, "Node", side_effect=lambda **kwargs: kwargs):
        actions = module._setup(context)
    node = next(action for action in actions
                if isinstance(action, dict) and action.get("executable") == "scan_planner_node")
    effective = node["parameters"][0]["manager.reference_path_tracking"]
    expected = yaml_value if launch_value is None else launch_value == "true"
    assert type(effective) is bool
    assert effective is expected
    assert node["parameters"][0]["optimization.lambda_reference_path"] == 0.07

    controller = next(action for action in actions
                      if isinstance(action, dict) and action.get("executable") == "closed_loop_controller")
    control = controller["parameters"][0]
    assert control["max_speed"] == node["parameters"][0]["manager.max_vel"] == 0.5
    assert control["max_acc"] == 0.4
    assert control["finish_dist"] == 0.12
    assert control["finish_speed"] == 0.07


@pytest.mark.parametrize("mode, route_file", [(1, False), (2, False), (3, False), (3, True)])
def test_sentry_launch_graph(tmp_path, monkeypatch, mode, route_file):
    """Load all three vehicle modes without starting ROS processes."""
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "logs"))
    adapter = Path(__file__).resolve().parents[1]
    planner = adapter.parent / "planner/plan_manage"
    spec = importlib.util.spec_from_file_location(
        "sentry_launch", adapter / "launch/sentry_scan.launch.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    args = context.launch_configurations
    assert args["navi_mode"] == "3"
    args["navi_mode"] = str(mode)
    if mode == 2:
        args["keypoints_file"] = str(planner / "config/waypoints.example.yaml")
    if route_file:
        args["reference_path_file"] = str(planner / "config/reference_path.example.yaml")
    shares = {"scan_planner": str(planner), "sentry_scan_adapter_cpp": str(adapter)}
    with patch.object(module, "get_package_share_directory", side_effect=shares.__getitem__), \
            patch.object(module, "Node", side_effect=lambda **kwargs: kwargs):
        actions = module._setup(context)
    nodes = {action["executable"]: action for action in actions if isinstance(action, dict)}
    expected = {"rm_input_adapter", "task_adapter", "scan_planner_node", "closed_loop_controller", "rviz2"}
    if route_file:
        expected.add("reference_path_publisher")
        publisher = nodes["reference_path_publisher"]
        assert publisher["remappings"] == [("initial_path", "task/path_in")]
        assert len(publisher["parameters"][0]["waypoints"]) >= 6
    assert set(nodes) == expected
    assert all(node["namespace"] == "sentry_scan" for node in nodes.values())
    assert nodes["closed_loop_controller"]["remappings"] == [("cmd_vel", "/cmd_vel")]
    assert nodes["scan_planner_node"]["parameters"][0]["fsm.navi_mode"] == mode
    if mode == 2:
        assert len(nodes["scan_planner_node"]["parameters"][1]["fsm.waypoints"]) >= 3
    for exe in ("rm_input_adapter", "task_adapter"):
        cfg = yaml.safe_load(Path(nodes[exe]["parameters"][0]).read_text())
        assert f"/sentry_scan/{exe}" in cfg
    rviz = yaml.safe_load(Path(nodes["rviz2"]["arguments"][1]).read_text())
    assert rviz["Visualization Manager"]["Global Options"]["Fixed Frame"] == "odom"
