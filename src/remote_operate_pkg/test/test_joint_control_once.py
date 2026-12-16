"""Exercise trajectory publication without creating a ROS node or using DDS."""

import importlib.util
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from sensor_msgs.msg import JointState


source = Path(__file__).resolve().parents[1]/'remote_operate_pkg/joint_control.py'
spec = importlib.util.spec_from_file_location('joint_control_under_test', source)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


@pytest.fixture
def controller():
    # Bypass Node.__init__: no context, publishers, services or discovery.
    node = object.__new__(module.JointControl)
    node.control_joints = [f'{side}_Arm_Joint{i}' for side in ('Left', 'Right')
                           for i in range(1, 8)]+['Neck_Joint1', 'Neck_Joint2']
    node.first_receive = True
    node.current_positions = None
    node.duration, node.steps = 2, 100
    node.subscription = object()
    node.left_arm_publisher = Mock()
    node.right_arm_publisher = Mock()
    node.neck_publisher = Mock()
    for publisher in (node.left_arm_publisher, node.right_arm_publisher, node.neck_publisher):
        publisher.get_subscription_count.return_value = 1
    node.get_logger = Mock(return_value=Mock())
    node.create_timer = Mock()
    node.destroy_subscription = Mock()
    node.shutdown_node = Mock()
    node.targets = [float(i)/100 for i in range(16)]
    node.get_parameter = Mock(return_value=SimpleNamespace(
        get_parameter_value=lambda: SimpleNamespace(double_array_value=node.targets)))
    return node


def feedback(node, shift=0.):
    # Feedback order differs from the command's arm/neck order.
    names = list(reversed(node.control_joints))
    positions = {name: .001*i+shift for i, name in enumerate(node.control_joints)}
    return JointState(name=names, position=[positions[n] for n in names])


def test_fifty_hz_feedback_does_not_restart_trajectory_or_shutdown_timer(controller):
    node = controller
    node.joint_state_callback(feedback(node))
    for i in range(1, 151):
        node.joint_state_callback(feedback(node, shift=i*.0001))
    for publisher, expected in (
        (node.left_arm_publisher, node.targets[:7]),
        (node.right_arm_publisher, node.targets[7:14]),
        (node.neck_publisher, node.targets[14:])):
        assert publisher.publish.call_count == 1
        trajectory = publisher.publish.call_args.args[0]
        assert len(trajectory.points) == 101
        assert list(trajectory.points[-1].positions) == pytest.approx(expected)
        assert trajectory.points[-1].time_from_start.sec == 2
    assert list(node.left_arm_publisher.publish.call_args.args[0].points[0].positions) == pytest.approx(
        [.001*i for i in range(7)])
    node.create_timer.assert_called_once_with(3., node.shutdown_node)
    node.destroy_subscription.assert_called_once()


def test_partial_feedback_waits_for_complete_joint_names_before_capturing_start(controller):
    node = controller
    node.joint_state_callback(JointState(name=['Left_Arm_Joint6'], position=[.1]))
    assert node.first_receive
    node.left_arm_publisher.publish.assert_not_called()
    node.joint_state_callback(feedback(node))
    node.left_arm_publisher.publish.assert_called_once()


def test_one_shot_waits_for_receivers_and_uses_feedback_at_publish_time(controller):
    node = controller
    node.right_arm_publisher.get_subscription_count.return_value = 0
    node.joint_state_callback(feedback(node))
    for publisher in (node.left_arm_publisher, node.right_arm_publisher, node.neck_publisher):
        assert publisher.publish.call_count == 0
    assert node.first_receive
    node.right_arm_publisher.get_subscription_count.return_value = 1
    node.joint_state_callback(feedback(node, shift=.1))
    trajectory = node.left_arm_publisher.publish.call_args.args[0]
    assert list(trajectory.points[0].positions) == pytest.approx([.1+.001*i for i in range(7)])
    assert node.left_arm_publisher.publish.call_count == 1


@pytest.mark.parametrize('invalid', [float('nan'), float('inf')])
def test_nonfinite_feedback_is_not_used_as_a_trajectory_start(controller, invalid):
    node = controller
    msg = feedback(node)
    msg.position[0] = invalid
    node.joint_state_callback(msg)
    node.left_arm_publisher.publish.assert_not_called()
    assert node.first_receive


@pytest.mark.parametrize('targets', [[0.]*15, [0.]*15+[float('nan')]])
def test_invalid_target_never_publishes_any_partial_arm_command(controller, targets):
    node = controller
    node.targets[:] = targets
    node.joint_state_callback(feedback(node))
    for publisher in (node.left_arm_publisher, node.right_arm_publisher, node.neck_publisher):
        publisher.publish.assert_not_called()
    node.shutdown_node.assert_called_once()
