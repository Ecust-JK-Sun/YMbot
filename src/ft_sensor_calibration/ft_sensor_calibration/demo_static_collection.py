#!/usr/bin/env python3
"""Hardware-free interactive demo using isolated synthetic topics and frames."""

import argparse

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, WrenchStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from .collect_static_samples import StaticCollector
from .samples import rotation


def demo_parameters(output_dir='ft_calibration_demo_data'):
    return [Parameter(name, value=value) for name, value in {
        'wrench_topic': '/ft_demo/wrench',
        'wrench_type': 'geometry_msgs/msg/WrenchStamped',
        'wrench_stamp_source': 'sensor_header',
        'window_sec': 2.0,
        'joint_state_topic': '/ft_demo/joint_states',
        'base_frame': 'ft_demo_base',
        'sensor_frame': 'ft_demo_sensor',
        'output_dir': output_dir,
        'axis_sign_convention': 'SIMULATED: force = mass * R.T * gravity + bias',
        'load_description': 'SIMULATED ONLY: mass=1.2kg; COM=[0.01,0.02,-0.08]m',
    }.items()]


class DemoSensor(Node):
    def __init__(self):
        super().__init__('sensor_simulator', namespace='/ft_demo')
        self.pose_index = 0
        self.rng = np.random.default_rng(42)
        self.wrench_pub = self.create_publisher(WrenchStamped, '/ft_demo/wrench', qos_profile_sensor_data)
        self.joint_pub = self.create_publisher(JointState, '/ft_demo/joint_states', qos_profile_sensor_data)
        self.tf_pub = TransformBroadcaster(self)
        self.next_service = self.create_service(Trigger, '~/next_pose', self.next_pose)
        self.timer = self.create_timer(0.02, self.publish_sample)
        self.get_logger().info(
            '模拟数据源已启动（50 Hz），姿态 1/15。无需传感器或真实机器人。'
            '等待 3 秒后调用 /ft_demo/ft_gravity_collector/capture。')

    def next_pose(self, request, response):
        del request
        if self.pose_index >= 14:
            response.success = False
            response.message = '已到第 15 个模拟姿态；重新启动演练可从头开始。'
            return response
        self.pose_index += 1
        response.success = True
        response.message = f'已切换到模拟姿态 {self.pose_index+1}/15；等待 3 秒后采集。'
        self.get_logger().info(response.message)
        return response

    def publish_sample(self):
        stamp = self.get_clock().now().to_msg()
        theta = float(np.radians(20*self.pose_index))
        q = [0., float(np.sin(theta/2)), 0., float(np.cos(theta/2))]
        gravity_force = 1.2 * rotation(q).T @ np.array([0., 0., -9.80665])
        force = gravity_force + [0.2, -0.1, 0.3] + self.rng.normal(0, 0.01, 3)
        torque = (np.cross([0.01, 0.02, -0.08], gravity_force)
                  + [0.01, -0.02, 0.005] + self.rng.normal(0, 0.001, 3))
        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id = stamp, 'ft_demo_base'
        tf.child_frame_id = 'ft_demo_sensor'
        tf.transform.translation.z = 0.5
        tf.transform.rotation.x, tf.transform.rotation.y = q[:2]
        tf.transform.rotation.z, tf.transform.rotation.w = q[2:]
        self.tf_pub.sendTransform(tf)
        joints = JointState()
        joints.header.stamp = stamp
        joints.name, joints.position, joints.velocity = ['ft_demo_pitch_joint'], [theta], [0.]
        self.joint_pub.publish(joints)
        wrench = WrenchStamped()
        wrench.header.stamp, wrench.header.frame_id = stamp, 'ft_demo_sensor'
        wrench.wrench.force.x, wrench.wrench.force.y, wrench.wrench.force.z = map(float, force)
        wrench.wrench.torque.x, wrench.wrench.torque.y, wrench.wrench.torque.z = map(float, torque)
        self.wrench_pub.publish(wrench)


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', default='ft_calibration_demo_data',
                        help='演练输出目录，默认当前目录下的 ft_calibration_demo_data')
    options = parser.parse_args(remove_ros_args(args=args)[1:])
    rclpy.init(args=args)
    executor = SingleThreadedExecutor()
    nodes = []
    try:
        # Create the session first; report storage failure before claiming readiness.
        nodes.append(StaticCollector(namespace='/ft_demo',
                                     parameter_overrides=demo_parameters(options.output_dir)))
        nodes.append(DemoSensor())
        for node in nodes:
            executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    except OSError as exc:
        raise SystemExit(
            f'演练启动失败，无法创建输出目录 {options.output_dir!r}：{exc}。'
            '请使用 --output-dir 指定当前用户可写的目录。') from None
    finally:
        executor.shutdown()
        for node in reversed(nodes):
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
