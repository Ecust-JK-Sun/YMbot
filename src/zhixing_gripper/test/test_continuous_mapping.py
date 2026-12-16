import math
from threading import Lock
from types import SimpleNamespace

import pytest

from gripper.dual_gripper_controller import GripperController


def test_grasp_command_maps_linearly_to_position():
    config = {'open_position': 0, 'close_position': 9000}

    assert GripperController._grasp_to_target(0.0, config) == 0
    assert GripperController._grasp_to_target(0.25, config) == 2250
    assert GripperController._grasp_to_target(0.5, config) == 4500
    assert GripperController._grasp_to_target(1.0, config) == 9000


def test_grasp_command_is_clamped_to_normalized_range():
    config = {'open_position': 1000, 'close_position': 5000}

    assert GripperController._grasp_to_target(-1.0, config) == 1000
    assert GripperController._grasp_to_target(2.0, config) == 5000


def test_mapping_supports_reversed_position_direction():
    config = {'open_position': 9000, 'close_position': 0}

    assert GripperController._grasp_to_target(0.25, config) == 6750
    assert GripperController._position_to_grasp(6750, config) == 0.25


def test_position_feedback_is_clamped_to_normalized_range():
    config = {'open_position': 1000, 'close_position': 5000}

    assert GripperController._position_to_grasp(3000, config) == 0.5
    assert GripperController._position_to_grasp(0, config) == 0.0
    assert GripperController._position_to_grasp(6000, config) == 1.0


@pytest.mark.parametrize('value', [math.nan, math.inf, -math.inf])
def test_non_finite_grasp_command_is_rejected(value):
    config = {'open_position': 0, 'close_position': 9000}

    with pytest.raises(ValueError, match='finite'):
        GripperController._grasp_to_target(value, config)


def test_single_left_command_does_not_touch_right_gripper():
    driver = SimpleNamespace(_lock=Lock(), enable_left=True,
                             left_config={'open_position': 0, 'close_position': 9000},
                             _command_ids={'left': 8, 'right': 11}, _target_right=6000,
                             _grasp_to_target=GripperController._grasp_to_target)
    driver._queue_grasp = lambda side, value: GripperController._queue_grasp(driver, side, value)
    GripperController.left_grasp_callback(driver, SimpleNamespace(data=1.0))
    assert driver._target_left == 9000
    assert driver._target_right == 6000
    assert driver._command_ids == {'left': 9, 'right': 11}
