"""ROS delivery/TF tests in an isolated domain, with no hardware access."""

import json
import time

import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import TransformStamped, WrenchStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

from ft_sensor_calibration.gravity_compensator import GravityCompensator


@pytest.fixture(params=['legacy', 'document'])
def fixture(tmp_path, monkeypatch, request):
    monkeypatch.setenv('ROS_DOMAIN_ID', '93')
    rclpy.init(args=[])
    fit = dict(mass_kg=1.2, force_bias_N=[.2, -.1, .3],
               center_of_mass_sensor_m=[.01, .02, -.08],
               first_moment_kg_m=[.012, .024, -.096], torque_bias_Nm=[.01, -.02, .005],
               gravity_axis_rotation=np.diag([-1., 1., -1.]).tolist(), confirmed=False)
    path = tmp_path/'model.json'
    report = dict(
        schema_version=1, source_parameters=dict(base_frame='test_base', sensor_frame='test_sensor',
                                                 wrench_topic='/ft_comp_test/raw'),
        gravity_base_m_s2=[0., 0., -9.80665], axis_diagnostic_best_candidate=fit,
    )
    if request.param == 'document':
        report.update(schema_version=2, calibration_method='document', reference_frame='test_sensor',
                      document_fit=dict(mass_kg=fit['mass_kg'], com_sensor_m=fit['center_of_mass_sensor_m'],
                                        bias_force_N=fit['force_bias_N'], bias_torque_Nm=fit['torque_bias_Nm'],
                                        first_moment_kg_m=fit['first_moment_kg_m'],
                                        rotation_sensor_to_reference=np.diag([-1., 1., -1.]).tolist(),
                                        axes_confirmed=False))
    path.write_text(json.dumps(report))
    settings = dict(calibration_file=str(path), fit_variant='auto' if request.param == 'document' else 'axis_candidate', mount_frame='',
                    performance_log_enabled=True,
                    bias_output_dir=str(tmp_path/'bias_updates'),
                    input_topic='/ft_comp_test/raw', output_topic='/ft_comp_test/compensated',
                    prediction_topic='/ft_comp_test/model', aligned_raw_topic='/ft_comp_test/aligned')
    node = GravityCompensator(parameter_overrides=[Parameter(k, value=v) for k, v in settings.items()])
    helper = Node('compensation_test_client')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(helper)
    received = []
    helper.create_subscription(WrenchStamped, settings['output_topic'], received.append, qos_profile_sensor_data)
    raw_pub = helper.create_publisher(WrenchStamped, settings['input_topic'], qos_profile_sensor_data)

    def spin_until(predicate, timeout=1.):
        end = time.monotonic()+timeout
        while not predicate() and time.monotonic() < end:
            executor.spin_once(timeout_sec=.01)
        return predicate()

    assert spin_until(lambda: raw_pub.get_subscription_count() > 0 and node.output.get_subscription_count() > 0)
    yield node, helper, executor, received, raw_pub, spin_until
    executor.shutdown()
    helper.destroy_node()
    node.destroy_node()
    rclpy.shutdown()


def input_message(node):
    msg = WrenchStamped()
    stamp = node.get_clock().now().nanoseconds-50_000_000
    msg.header.stamp = Time(nanoseconds=stamp).to_msg()
    msg.header.frame_id = 'test_sensor'
    # Independent known model for identity base->sensor rotation and C=Y180.
    fg = np.array([0., 0., 1.2*9.80665])
    f = fg+[.2, -.1, .3]
    t = np.cross([.01, .02, -.08], fg)+[.01, -.02, .005]
    msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = map(float, f)
    msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z = map(float, t)
    return msg


def set_tf(node, stamp, parent='test_base', child='test_sensor', y_half_turn=False):
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = parent, child
    tf.header.stamp = stamp
    tf.transform.rotation.y = 1. if y_half_turn else 0.
    tf.transform.rotation.w = 0. if y_half_turn else 1.
    node.tf_buffer.set_transform(tf, 'synthetic_compensation_test')


def test_waits_for_exact_tf_and_publishes_compensated_wrench(fixture):
    node, helper, executor, received, raw_pub, spin_until = fixture
    msg = input_message(node)
    msg.wrench.force.x += 1.
    msg.wrench.force.y += 2.
    msg.wrench.force.z += 3.
    raw_pub.publish(msg)
    assert spin_until(lambda: node.received_count == 1)
    assert not received  # TF has not arrived.
    set_tf(node, msg.header.stamp)
    assert spin_until(lambda: bool(received))
    result = received[0]
    assert result.header == msg.header
    np.testing.assert_allclose([result.wrench.force.x, result.wrench.force.y, result.wrench.force.z],
                               [-1., 2., -3.], atol=1e-12)
    np.testing.assert_allclose([result.wrench.torque.x, result.wrench.torque.y, result.wrench.torque.z],
                               [0., 0., 0.], atol=1e-12)
    assert node.published_count == 1
    performance = node.performance.snapshot()['stages']
    assert performance['gravity_compensation']['count'] == 1
    assert performance['gravity_compensation']['last_ms'] > 0
    assert performance['gravity_output']['count'] == 1
    client = helper.create_client(Trigger, '/ft_gravity_compensator/status')
    assert client.wait_for_service(timeout_sec=1.)
    future = client.call_async(Trigger.Request())
    executor.spin_until_future_complete(future, timeout_sec=1.)
    assert json.loads(future.result().message)['published'] == 1


@pytest.mark.parametrize('failure', ['wrong_frame', 'nonfinite', 'old', 'zero_stamp', 'missing_exact_tf'])
def test_invalid_or_unsynchronized_data_never_published(fixture, failure):
    node, _, _, received, _, spin_until = fixture
    msg = input_message(node)
    if failure == 'wrong_frame':
        msg.header.frame_id = 'wrong'
    elif failure == 'nonfinite':
        msg.wrench.force.x = float('nan')
    elif failure == 'old':
        msg.header.stamp.sec -= 5
    elif failure == 'zero_stamp':
        msg.header.stamp.sec = msg.header.stamp.nanosec = 0
    elif failure == 'missing_exact_tf':
        old = Time(nanoseconds=node.get_clock().now().nanoseconds-1_000_000_000).to_msg()
        set_tf(node, old)  # Latest TF exists, but it is not valid at sample time.
    node.on_wrench(msg)
    assert spin_until(lambda: node.dropped_count > 0)
    assert not received and node.published_count == 0


def test_per_sample_log_separates_math_from_tf_and_queue_wait(fixture, capfd):
    node, *_ = fixture
    msg = input_message(node)
    set_tf(node, msg.header.stamp)
    node.on_wrench(msg)
    node.process_pending()
    node.log_performance()
    captured = capfd.readouterr()
    lines = (captured.err+'\n'+captured.out).splitlines()
    events = [json.loads(line.split('[PERF] ', 1)[1]) for line in lines if '[PERF] ' in line]
    stages = {event['stage']: event for event in events}
    assert stages['gravity_compensation']['duration_ms'] > 0
    assert stages['gravity_output']['duration_ms'] >= stages['gravity_compensation']['duration_ms']
    assert stages['gravity_output']['queue_wait_ms'] >= 0
    assert stages['gravity_output']['tf_lookup_ms'] >= 0


def test_mount_rotation_change_is_rejected(fixture):
    node, _, _, received, _, spin_until = fixture
    node.p['mount_frame'] = 'test_base'
    msg = input_message(node)
    set_tf(node, msg.header.stamp, y_half_turn=True)
    node.on_wrench(msg)
    assert spin_until(lambda: node.dropped_count == 1)
    assert '安装旋转' in node.last_error
    assert not received and node.published_count == 0


def fill_bias_window(node):
    """Four seconds of independent static data with a changed sensor bias."""
    now = node.get_clock().now().nanoseconds
    f_bias, t_bias = np.array([1.1, -.7, 2.3]), np.array([.04, -.03, .02])
    fg = np.array([0., 0., 1.2*9.80665])
    torque = np.cross([.01, .02, -.08], fg)+t_bias
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = 'test_base', 'test_sensor'
    tf.transform.rotation.w = 1.
    node.tf_buffer.set_transform_static(tf, 'synthetic_bias_test')
    for offset in range(4_200_000_000, 0, -20_000_000):
        stamp = now-offset
        joint = JointState()
        joint.header.stamp = Time(nanoseconds=stamp).to_msg()
        joint.name, joint.position, joint.velocity = ['joint1'], [.2], [float('nan')]
        node.bias_joints.append((stamp, joint))
        if offset % 100_000_000 == 0:
            msg = WrenchStamped()
            msg.header.stamp, msg.header.frame_id = joint.header.stamp, 'test_sensor'
            msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = map(float, fg+f_bias)
            msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z = map(float, torque)
            node.bias_wrenches.append((stamp, msg))
    return f_bias, t_bias


def test_manual_bias_service_preserves_gravity_and_external_wrench(fixture):
    node, helper, executor, _, _, _ = fixture
    f_bias, t_bias = fill_bias_window(node)
    old_force, old_torque = node.model.force_bias.copy(), node.model.torque_bias.copy()
    model = node.model
    mass, center, axes = model.mass, model.center.copy(), model.axis_rotation.copy()
    client = helper.create_client(Trigger, '/ft_gravity_compensator/recalibrate_bias')
    assert client.wait_for_service(timeout_sec=1.)
    future = client.call_async(Trigger.Request())
    executor.spin_until_future_complete(future, timeout_sec=1.)
    assert future.result().success, future.result().message
    np.testing.assert_allclose(model.force_bias, f_bias, atol=1e-12)
    np.testing.assert_allclose(model.torque_bias, t_bias, atol=1e-12)
    assert model.mass == mass and node.bias_revision == 1
    np.testing.assert_array_equal(model.center, center)
    np.testing.assert_array_equal(model.axis_rotation, axes)
    from pathlib import Path
    audit = json.loads(Path(node.last_bias_update_file).read_text())
    assert audit['operator_no_contact'] and audit['sample_count'] >= 39
    assert audit['stability_metrics']['joint_velocity_missing_fraction'] == 1.
    np.testing.assert_array_equal(audit['old_force_bias_N'], old_force)
    np.testing.assert_array_equal(audit['old_torque_bias_Nm'], old_torque)
    original = json.loads(Path(model.report_path).read_text())
    original_bias = (original['document_fit']['bias_force_N'] if original['schema_version'] == 2
                     else original['axis_diagnostic_best_candidate']['force_bias_N'])
    np.testing.assert_array_equal(original_bias, old_force)
    # A different pose has gravity along +Y in measurement axes, not +Z.
    other_R = np.array([[1., 0., 0.], [0., 0., -1.], [0., 1., 0.]])
    fg = np.array([0., -1.2*9.80665, 0.])
    free_f, free_t = fg+f_bias, np.cross(center, fg)+t_bias
    (f, t), _, _ = model.compensate(free_f, free_t, other_R)
    np.testing.assert_allclose(f, 0., atol=1e-12)
    np.testing.assert_allclose(t, 0., atol=1e-12)
    (f, t), _, _ = model.compensate(free_f+[1., 2., 3.], free_t+[.1, .2, .3], other_R)
    np.testing.assert_allclose(f, [-1., 2., -3.], atol=1e-12)
    np.testing.assert_allclose(t, [-.1, .2, -.3], atol=1e-12)


@pytest.mark.parametrize('failure', ['missing_joints', 'moving', 'malformed_velocity', 'inf_velocity',
                                    'noisy_force', 'stale', 'bad_frame', 'bad_stamp', 'disk_failure'])
def test_failed_bias_update_leaves_model_unchanged(fixture, failure, tmp_path):
    node, _, _, _, _, _ = fixture
    fill_bias_window(node)
    old_force, old_torque = node.model.force_bias.copy(), node.model.torque_bias.copy()
    if failure == 'missing_joints':
        node.bias_joints.clear()
    elif failure == 'moving':
        node.bias_joints[-1][1].position = [.3]
    elif failure == 'malformed_velocity':
        node.bias_joints[-1][1].velocity = [0., 0.]
    elif failure == 'inf_velocity':
        node.bias_joints[-1][1].velocity = [float('inf')]
    elif failure == 'noisy_force':
        node.bias_wrenches[-3][1].wrench.force.x += 10.
    elif failure == 'stale':
        while node.bias_wrenches and node.bias_wrenches[-1][0] > node.get_clock().now().nanoseconds-500_000_000:
            node.bias_wrenches.pop()
    elif failure == 'bad_frame':
        node.bias_wrenches[-1][1].header.frame_id = 'wrong'
    elif failure == 'bad_stamp':
        node.bias_wrenches[-1][1].header.stamp.sec = 0
        node.bias_wrenches[-1][1].header.stamp.nanosec = 0
    elif failure == 'disk_failure':
        path = tmp_path/'not_a_directory'
        path.write_text('occupied')
        node.p['bias_output_dir'] = str(path)
    response = node.recalibrate_bias(Trigger.Request(), Trigger.Response())
    assert not response.success
    np.testing.assert_array_equal(node.model.force_bias, old_force)
    np.testing.assert_array_equal(node.model.torque_bias, old_torque)
    assert node.bias_revision == 0 and node.last_bias_update_file == ''


def test_clock_reversal_clears_bias_history(fixture):
    node, _, _, _, _, _ = fixture
    fill_bias_window(node)
    node.last_clock = node.get_clock().now().nanoseconds+1_000_000_000
    node.clock_ns()
    assert not node.bias_wrenches and not node.bias_joints


def test_static_reference_capture_allows_normal_tf_arrival_delay(fixture):
    import copy
    node, *_ = fixture
    fill_bias_window(node)
    newest = copy.deepcopy(node.bias_wrenches[-1][1])
    newest_force = node.bias_joints[-1][0]
    newest.header.stamp = Time(nanoseconds=newest_force).to_msg()
    node.bias_wrenches.append((newest_force, newest))
    # Emulate TF arriving 60 ms behind force: querying the latest force stamp
    # fails even though this tool has remained completely stationary.
    node.tf_buffer.clear()
    first = node.bias_wrenches[0][1].header.stamp
    set_tf(node, first)
    set_tf(node, Time(nanoseconds=newest_force-40_000_000).to_msg())
    node.p['bias_capture_delay_sec'] = 0.
    failed = node.recalibrate_bias(Trigger.Request(), Trigger.Response())
    assert not failed.success and 'extrapolation' in failed.message.lower()
    node.p['bias_capture_delay_sec'] = .1
    result = node.recalibrate_bias(Trigger.Request(), Trigger.Response())
    assert result.success, result.message
    assert node.reference_ready and node.bias_revision == 1
    # Once the next exact-time TF arrives, output at the SAME pose is valid.
    msg = input_message(node)
    msg.header.stamp = Time(nanoseconds=node.reference_activation_ns+1).to_msg()
    set_tf(node, msg.header.stamp)
    node.on_wrench(msg); node.process_pending()
    assert node.published_count == 1


def test_hardware_tare_reference_cancels_gravity_change_and_preserves_contact(fixture):
    node, helper, _, sensor_received, _, spin_until = fixture
    node.p['require_bias_capture'] = True
    node.reference_ready = False
    old = input_message(node)
    node.on_wrench(old); node.process_pending()
    assert node.published_count == 0 and not sensor_received
    node.bias_wrenches.clear(); node.bias_joints.clear()
    fill_bias_window(node)
    # Hardware tare removed ALL six measurements at the reference orientation.
    for _, msg in node.bias_wrenches:
        msg.wrench.force.x = msg.wrench.force.y = msg.wrench.force.z = 0.
        msg.wrench.torque.x = msg.wrench.torque.y = msg.wrench.torque.z = 0.
    mass, center = node.model.mass, node.model.center.copy()
    response = node.recalibrate_bias(Trigger.Request(), Trigger.Response())
    assert response.success, response.message
    assert node.reference_ready and node.bias_revision == 1 and node.model.mass == mass
    fg0 = np.array([0., 0., 1.2*9.80665])
    np.testing.assert_allclose(node.model.force_bias, -fg0, atol=1e-12)
    np.testing.assert_allclose(node.model.torque_bias, -np.cross(center, fg0), atol=1e-12)
    base_received = []
    helper.create_subscription(WrenchStamped, node.p['base_output_topic'], base_received.append,
                               qos_profile_sensor_data)
    assert spin_until(lambda: node.base_output.get_subscription_count() > 0)
    from scipy.spatial.transform import Rotation
    R = Rotation.from_euler('xyz', [17., -12., 23.], degrees=True).as_matrix()
    q = Rotation.from_matrix(R).as_quat()
    C = np.diag([-1., 1., -1.])
    fg = 1.2*C @ R.T @ np.array([0., 0., -9.80665])
    for ext_f, ext_t in [(np.zeros(3), np.zeros(3)),
                         (np.array([1., 2., 3.]), np.array([.1, -.2, .3]))]:
        msg = input_message(node)
        msg.header.stamp = node.get_clock().now().to_msg()
        tf = TransformStamped()
        tf.header.stamp = msg.header.stamp
        tf.header.frame_id, tf.child_frame_id = 'test_base', 'test_sensor'
        tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, tf.transform.rotation.w = q
        tf.transform.translation.x, tf.transform.translation.y = 10., 20.
        node.tf_buffer.clear()
        node.tf_buffer.set_transform_static(tf, 'tare_test')
        msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = map(float, fg-fg0+ext_f)
        torque = np.cross(center, fg-fg0)+ext_t
        msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z = map(float, torque)
        count = node.published_count
        node.on_wrench(msg); node.process_pending()
        assert spin_until(lambda: len(base_received) >= count+1 and len(sensor_received) >= count+1)
        result = base_received[-1]
        assert result.header.frame_id == 'test_base' and result.header.stamp == msg.header.stamp
        np.testing.assert_allclose([result.wrench.force.x, result.wrench.force.y, result.wrench.force.z],
                                   R @ C.T @ ext_f, atol=1e-12)
        np.testing.assert_allclose([result.wrench.torque.x, result.wrench.torque.y, result.wrench.torque.z],
                                   R @ C.T @ ext_t, atol=1e-12)  # No translation lever arm.
        local = sensor_received[-1]
        np.testing.assert_allclose([local.wrench.force.x, local.wrench.force.y, local.wrench.force.z],
                                   C.T @ ext_f, atol=1e-12)


def test_reference_activation_rejects_old_acquisition_and_clock_reversal_invalidates_it(fixture):
    node, _, _, received, _, _ = fixture
    node.p['require_bias_capture'] = True
    fill_bias_window(node)
    assert node.recalibrate_bias(Trigger.Request(), Trigger.Response()).success
    msg = input_message(node)  # Sample acquired BEFORE reference activation.
    node.on_wrench(msg); node.process_pending()
    assert not received and node.published_count == 0
    node.last_clock = node.get_clock().now().nanoseconds+1_000_000_000
    node.clock_ns()
    assert not node.reference_ready and node.reference_activation_ns == 0


def test_failed_hardware_tare_recapture_disables_old_reference(fixture):
    node, *_ = fixture
    node.p['require_bias_capture'] = True
    fill_bias_window(node)
    assert node.recalibrate_bias(Trigger.Request(), Trigger.Response()).success
    node.bias_joints.clear()
    result = node.recalibrate_bias(Trigger.Request(), Trigger.Response())
    assert not result.success and not node.reference_ready
    assert node.bias_revision == 1  # No model mutation on a failed validation.
