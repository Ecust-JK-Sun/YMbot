"""Hardware completion and command correlation, using a fake Modbus bus."""

import json
import threading
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from std_msgs.msg import Float32MultiArray

from gripper import dual_gripper_controller as control
from gripper.GripperInstance import GripperInstance, MODEL_CTAG2F90D, MODEL_CTAG2F120


@pytest.fixture
def driver(monkeypatch):
    node = object.__new__(control.GripperController)
    node._lock = threading.Lock()
    node.get_logger = Mock(return_value=Mock())
    node.side = 'both'
    node.min_cmd_interval = 0.05
    node.status_settle_time = 0.2
    node._command_ids = dict(left=0, right=0)
    node._sent_command_ids = dict(left=0, right=0)
    node._motion_sent_at = dict(left=float('-inf'), right=float('-inf'))
    node.hands_pub = Mock()
    node.hands_status_pub = Mock()
    node.test_time = [1.0]
    monkeypatch.setattr(control, 'time', SimpleNamespace(monotonic=lambda: node.test_time[0]))
    node.registers = {}
    for side, model, maximum in (
        ('left', MODEL_CTAG2F90D, 9000), ('right', MODEL_CTAG2F120, 12000),
    ):
        registers = {}
        node.registers[side] = registers
        instrument = Mock()
        instrument.read_register.side_effect = lambda address, _r=registers, **kw: _r.get(address, 0)
        setattr(node, f'gripper_{side}', GripperInstance(instrument, 1, Mock(), model=model))
        setattr(node, f'enable_{side}', True)
        setattr(node, f'{side}_config', dict(
            open_position=0, close_position=maximum, force=50 if side == 'left' else 10,
            speed=10, acceleration=50, deceleration=50,
        ))
        setattr(node, f'_target_{side}', None)
        setattr(node, f'_sent_{side}', None)
        setattr(node, f'_last_send_{side}', 0.0)
    node.registers['left'].update({0x0418: 0, 0x0419: 4000, 0x0401: 0x8018})
    node.registers['right'].update({0x060D: 0, 0x060E: 6000, 0x0601: 1, 0x0604: 1})
    return node


def close(node):
    node.hand_grasp_callback(Float32MultiArray(data=[1.0, 1.0]))


def test_completion_is_invalid_until_command_is_sent_and_settled(driver):
    assert not driver._read_hand_feedback('left')['valid']
    close(driver)
    assert not driver._read_hand_feedback('left')['valid']
    driver.control_loop()
    assert not driver._read_hand_feedback('left')['valid']
    driver.test_time[0] += 0.21
    driver.pub_hands_state()
    status = json.loads(driver.hands_status_pub.publish.call_args.args[0].data)
    for side, force in (('left', 50), ('right', 10)):
        hand = status[side]
        assert hand['valid'] and hand['ready'] and hand['torque_reached']
        assert not hand['position_reached']
        assert 0 < hand['position'] < 1.0
        assert hand['command_id'] == 1
        assert hand['target'] == 1.0
        assert hand['target_force'] == force
        getattr(driver, f'gripper_{side}').instrument.write_register.assert_any_call(
            0x0105, force, functioncode=6,
        )


def test_repeated_target_is_acknowledged_without_retrigger(driver):
    close(driver)
    driver.control_loop()
    driver.test_time[0] += 0.3
    counts = [g.instrument.write_register.call_count for g in (
        driver.gripper_left, driver.gripper_right,
    )]
    close(driver)
    assert not driver._read_hand_feedback('left')['valid']
    driver.control_loop()
    assert driver._read_hand_feedback('left')['valid']
    assert driver._read_hand_feedback('left')['command_id'] == 2
    assert counts == [g.instrument.write_register.call_count for g in (
        driver.gripper_left, driver.gripper_right,
    )]


def test_failed_write_or_read_cannot_report_completion(driver):
    close(driver)
    driver.gripper_left.instrument.write_register.side_effect = IOError('write failed')
    driver.control_loop()
    driver.test_time[0] += 0.3
    assert not driver._read_hand_feedback('left')['valid']
    driver.gripper_right.instrument.read_register.side_effect = IOError('read failed')
    hand = driver._read_hand_feedback('right')
    assert not hand['valid']
    assert 'read failed' in hand['error']


def test_alarm_or_disabled_hand_cannot_report_completion(driver):
    close(driver)
    driver.control_loop()
    driver.test_time[0] += 0.3
    driver.registers['left'][0x0402] = 4
    hand = driver._read_hand_feedback('left')
    assert not hand['valid'] and hand['alarm'] == 4
    driver.enable_right = False
    assert not driver._read_hand_feedback('right')['valid']


def test_drop_alarm_keeps_raw_alarm_and_independent_feedback_validity(driver):
    driver.registers['left'][0x0403] = 0x1000
    assert not driver._read_hand_feedback('left')['feedback_valid']
    close(driver)
    assert not driver._read_hand_feedback('left')['feedback_valid']
    driver.control_loop()
    assert not driver._read_hand_feedback('left')['feedback_valid']
    driver.test_time[0] += 0.3
    hand = driver._read_hand_feedback('left')
    assert hand['feedback_valid'] and not hand['valid']
    assert hand['model'] == 'ctag2f90d'
    assert hand['alarm'] == 0x10000000
    assert hand['ready'] and hand['torque_reached']

    driver.gripper_left.safe = False
    assert not driver._read_hand_feedback('left')['feedback_valid']
    driver.gripper_left.safe = True
    driver.gripper_left.instrument.read_register.side_effect = IOError('read failed')
    assert not driver._read_hand_feedback('left')['feedback_valid']


def test_target_change_during_feedback_read_invalidates_sample(driver):
    close(driver)
    driver.control_loop()
    driver.test_time[0] += 0.3
    original = driver.gripper_left.read_motion_status

    def change_target():
        driver.hand_grasp_callback(Float32MultiArray(data=[0.0, 0.0]))
        return original()

    driver.gripper_left.read_motion_status = change_target
    assert not driver._read_hand_feedback('left')['valid']
