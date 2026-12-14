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
        "shadow_launch", package / "launch/sentry_scan_shadow.launch.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    config_dir = tmp_path / "config"
    config_dir.mkdir()
    planner = yaml.safe_load((workspace_src / "planner/plan_manage/config/sentry_planner.yaml").read_text())
    planner["/sentry_sim/scan_planner_node"]["ros__parameters"][
        "manager.reference_path_tracking"] = yaml_value
    parameters = planner["/sentry_sim/scan_planner_node"]["ros__parameters"]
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
