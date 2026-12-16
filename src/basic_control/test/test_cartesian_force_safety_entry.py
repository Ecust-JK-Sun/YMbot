"""Exercise robot entry routing without ROS contexts, DDS or robot commands."""

import importlib.util
from pathlib import Path
import sys
from types import ModuleType
from unittest.mock import Mock

import pytest
import yaml


WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPT = WORKSPACE / "cartesian_force_safety_demo.py"
CONFIG = WORKSPACE / "src/basic_control/cfg/x_axis_admittance_real_test.yaml"
spec = importlib.util.spec_from_file_location("force_safety_demo_entry", SCRIPT)
entry = importlib.util.module_from_spec(spec)
spec.loader.exec_module(entry)


@pytest.fixture
def runner(monkeypatch):
    module = ModuleType("basic_control.cartesian_force_safety")
    module.main = Mock()
    monkeypatch.setitem(sys.modules, module.__name__, module)
    monkeypatch.setattr(sys, "path", list(sys.path))
    monkeypatch.delenv("ROS_DOMAIN_ID", raising=False)
    monkeypatch.delenv("FASTDDS_BUILTIN_TRANSPORTS", raising=False)
    return module.main


def test_default_routes_to_robot_with_existing_hardware_configuration(runner, monkeypatch):
    assert entry.main([]) == 0
    runner.assert_called_once_with(args=["--ros-args", "--params-file", str(CONFIG)])
    params = yaml.safe_load(CONFIG.read_text())["x_axis_admittance"]["ros__parameters"]
    assert params["enable_motion"] is True
    assert params["wrench_topic"] == "/kl6e/wrench_compensated_zeroed"
    assert params["joint_state_topic"] == "/joint_states"
    assert params["action_name"] == "/left_arm_controller/follow_joint_trajectory"
    assert params["sensor_frame"] == "sensor_frame"
    assert params["tcp_frame"] == "left_gripper_link"
    assert params["use_target_topic"] is False
    assert entry.os.environ["ROS_DOMAIN_ID"] == "7"
    assert entry.os.environ["FASTDDS_BUILTIN_TRANSPORTS"] == "UDPv4"


def test_preview_remains_disabled_after_ros_motion_override(runner):
    assert entry.main(["--preview", "--ros-args", "-p", "enable_motion:=true"]) == 0
    assert runner.call_args.kwargs["args"][-3:] == [
        "--ros-args", "-p", "enable_motion:=false"]


def test_custom_config_and_ros_remaps_are_forwarded(runner, tmp_path):
    config = tmp_path / "robot.yaml"
    config.write_text(CONFIG.read_text())
    assert entry.main(["--mode", "robot", "--config", str(config),
                       "--ros-args", "-r", "wrench:=/alternate"]) == 0
    runner.assert_called_once_with(args=[
        "--ros-args", "--params-file", str(config), "-r", "wrench:=/alternate"])


def test_downloaded_script_finds_workspace_from_unrelated_directory(runner, monkeypatch, tmp_path):
    downloads = tmp_path / "Downloads"
    downloads.mkdir()
    monkeypatch.setattr(entry, "__file__", str(downloads / SCRIPT.name))
    monkeypatch.chdir(downloads)
    monkeypatch.setattr(entry.Path, "home", lambda: WORKSPACE.parent)
    assert entry.main(["--preview"]) == 0
    assert runner.call_args.kwargs["args"][2] == str(CONFIG)


def test_explicit_ros_environment_is_preserved(runner, monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", "007")
    monkeypatch.setenv("FASTDDS_BUILTIN_TRANSPORTS", "LARGE_DATA")
    entry.main(["--preview"])
    assert entry.os.environ["ROS_DOMAIN_ID"] == "007"
    assert entry.os.environ["FASTDDS_BUILTIN_TRANSPORTS"] == "LARGE_DATA"


@pytest.mark.parametrize("arguments", [
    ["--force-torque", "8", "0", "0", "0", "0", "0"],
    ["--current-tcp", "0.4", "0", "0.3", "0", "0", "0"],
    ["--config", "/missing/robot.yaml"],
    ["--workspace", "/missing/YMbot_ROS2"],
])
def test_invalid_hardware_arguments_never_start_ros(runner, arguments):
    with pytest.raises(SystemExit) as exc:
        entry.main(arguments)
    assert exc.value.code == 2
    runner.assert_not_called()


@pytest.mark.parametrize("mode", ["demo", "constant"])
def test_offline_modes_do_not_enter_robot_control(runner, mode, capsys):
    assert entry.main(["--mode", mode, "--steps", "1"]) == 0
    runner.assert_not_called()
    assert "OFFLINE ONLY" in capsys.readouterr().out


def test_help_does_not_import_or_start_robot_control(runner):
    with pytest.raises(SystemExit) as exc:
        entry.main(["--help"])
    assert exc.value.code == 0
    runner.assert_not_called()
