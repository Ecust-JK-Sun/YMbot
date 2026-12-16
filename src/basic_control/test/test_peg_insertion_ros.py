"""Real DDS/Action lifecycle in an isolated domain with a synthetic robot."""

import os
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
pytestmark=pytest.mark.skipif(os.environ.get("YMBOT_RUN_ISOLATED_ROS_TESTS")!="1",
                            reason="requires explicitly isolated ROS domain")


def wait_for(predicate,node=None,timeout=5.):
    end=time.monotonic()+timeout
    while time.monotonic()<end:
        if node is not None:assert node.state!="fault",node.reason
        if predicate():return
        time.sleep(.005)
    assert predicate(),"isolated insertion condition timed out"


@pytest.mark.parametrize("late_acceptance",[False,True])
@pytest.mark.parametrize("blocked_contact",[False,True])
def test_real_action_completion_fences_cancels_confirms_and_holds(late_acceptance,blocked_contact,monkeypatch):
    import rclpy
    from control_msgs.action import FollowJointTrajectory
    from geometry_msgs.msg import TransformStamped,WrenchStamped
    from rclpy.action import ActionServer,GoalResponse,CancelResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.context import Context
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from sensor_msgs.msg import JointState
    from tf2_msgs.msg import TFMessage
    from basic_control.peg_insertion import PegInsertion
    from basic_control.x_admittance_core import JOINTS
    from basic_control.x_admittance_executor import ManagedMultiThreadedExecutor
    from test_peg_insertion_core import profile

    assert os.environ.get("ROS_DOMAIN_ID") not in (None,"0","7")
    monkeypatch.setattr("basic_control.x_admittance_ik.check_ik_dependencies",lambda **kw:None)

    class Planner:
        def __init__(self,q):
            self.locked_body_neck=q[14:].copy()
            self.last_diagnostics=None
            self.checker=SimpleNamespace(_perform_collision_check=lambda q:False)
        def verify_model_feedback(self,snapshot):pass
        def plan(self,snapshot,target,reference,direction):
            goal=snapshot["q"][:7].copy();goal[0]=target[2,3]/.1
            goal[1]=target[0,3]/.1
            goal[2]=np.arctan2(target[0,2],target[0,0])
            self.last_diagnostics={"goal_left_feedback_aligned_pose":target.tolist()}
            return goal

    class Controller(PegInsertion):
        def create_planner(self,q):return Planner(q)

    context=Context();rclpy.init(args=[],context=context)
    namespace="/isolated_peg_insertion"
    p=profile();p.update(enable_motion=True,planner_process_enabled=False,performance_log_enabled=False,
                         wrench_topic=namespace+"/wrench",joint_state_topic=namespace+"/joints",
                         action_name=namespace+"/follow_joint_trajectory",
                         trajectory_topic=namespace+"/joint_trajectory")
    node=Controller(context=context,namespace=namespace,
                    parameter_overrides=[Parameter(n,value=v) for n,v in p.items()])
    source=Node("isolated_insertion_source",context=context)
    tf_pub=source.create_publisher(TFMessage,"/tf",20)
    q_pub=source.create_publisher(JointState,p["joint_state_topic"],10)
    w_pub=source.create_publisher(WrenchStamped,p["wrench_topic"],10)
    data_lock=threading.Lock();position=np.zeros(7);force=[0.];torque=[0.]
    received,accept,terminal,cancel_seen=(threading.Event() for _ in range(4))
    if not late_acceptance:accept.set()

    def goal_callback(_):
        received.set();assert accept.wait(4.)
        return GoalResponse.ACCEPT

    def execute(handle):
        end=time.monotonic()+5.
        while time.monotonic()<end:
            if handle.is_cancel_requested:
                cancel_seen.set()
                if terminal.is_set():
                    handle.canceled()
                    return FollowJointTrajectory.Result(error_code=0)
            time.sleep(.005)
        handle.abort()
        return FollowJointTrajectory.Result(error_code=-1,error_string="isolated server timed out")

    server=ActionServer(source,FollowJointTrajectory,p["action_name"],execute,
                         goal_callback=goal_callback,cancel_callback=lambda _:CancelResponse.ACCEPT,
                         callback_group=ReentrantCallbackGroup())

    def publish():
        stamp=source.get_clock().now().to_msg()
        with data_lock:q=position.copy();f=force[0];ty=torque[0]
        transforms=[]
        for frame in ("sensor_frame","left_gripper_link","right_gripper_link"):
            t=TransformStamped();t.header.frame_id="base_link";t.child_frame_id=frame
            t.header.stamp=stamp;t.transform.rotation.w=1.
            if frame=="left_gripper_link":t.transform.translation.z=.1*q[0]
            if frame=="sensor_frame":
                # Rotate sensor +X into base +Z, matching the corrected task.
                t.transform.rotation.y=-np.sqrt(.5)
                t.transform.rotation.w=np.sqrt(.5)
            transforms.append(t)
        tf_pub.publish(TFMessage(transforms=transforms))
        msg=JointState();msg.header.stamp=stamp;msg.name=list(JOINTS)
        msg.position=np.r_[q,np.zeros(13)].tolist();q_pub.publish(msg)
        wrench=WrenchStamped();wrench.header.stamp=stamp;wrench.header.frame_id="sensor_frame"
        wrench.wrench.force.x=f;wrench.wrench.torque.y=ty;w_pub.publish(wrench)

    timer=source.create_timer(.02,publish)
    control=ManagedMultiThreadedExecutor(num_threads=4,context=context)
    publishers=MultiThreadedExecutor(num_threads=4,context=context)
    control.add_node(node);publishers.add_node(source)
    threads=[threading.Thread(target=e.spin,daemon=True) for e in (control,publishers)]
    for thread in threads:thread.start()
    try:
        response=None;deadline=time.monotonic()+4.
        while time.monotonic()<deadline:
            response=node.start(None,SimpleNamespace())
            if response.success:break
            time.sleep(.02)
        assert response.success,response.message
        wait_for(lambda:node.state=="running",node)
        assert received.wait(3.)
        with data_lock:force[0]=2.
        wait_for(lambda:node.insertion.phase=="inserting",node)
        generation=node.generation
        with data_lock:
            position[0]=-.2 if blocked_contact else -.4
            force[0]=5.2
            torque[0]=-.1 if blocked_contact else 0.
        wait_for(lambda:node.insertion.phase=="cancelling",node)
        with node.lock:
            assert node.generation==generation+1 and node.ready_plan is None
            sent=node.transport.sent
        accept.set()
        assert cancel_seen.wait(3.)
        time.sleep(.12)
        with node.lock:
            assert node.insertion.phase=="cancelling" and node.transport.sent==sent
        terminal.set()
        if blocked_contact:
            wait_for(lambda:node.insertion.phase=="aligning",node)
            wait_for(lambda:node.transport.sent>sent,node)
            with node.lock:
                assert node.insertion.confirm_samples==0
                assert node.latest_target[2,3] == pytest.approx(-.02, abs=1e-12, rel=0.)
                assert node.insertion.velocity[4]>0.
            with data_lock:position[0]=-.4;torque[0]=0.
        wait_for(lambda:node.insertion.phase=="completed",node,timeout=6.)
        with node.lock:sent=node.transport.sent
        with node.lock:held=node.latest_target.copy()
        with data_lock:force[0]=8.
        time.sleep(.25)
        with node.lock:
            assert node.state=="running" and node.insertion.phase=="completed"
            assert node.transport.sent==sent and node.transport.quiescent
            np.testing.assert_array_equal(node.latest_target,held)
            assert node.insertion.depth==pytest.approx(.04)
            assert node.insertion.status()["confirmation_elapsed_sec"]==3.
            assert node.reference[2,3]==0.
            np.testing.assert_array_equal(held[:2,3],np.zeros(2))
    finally:
        accept.set();terminal.set()
        node.stop(None,SimpleNamespace())
        deadline=time.monotonic()+1.
        while not node.transport.quiescent and time.monotonic()<deadline:time.sleep(.01)
        timer.cancel()
        control.shutdown()
        publishers.shutdown()
        for thread in threads:
            thread.join(timeout=2.);assert not thread.is_alive()
        # Jazzy's stock executor does not join its worker pool itself. Join only
        # after its spin thread has stopped accepting new work.
        publishers._executor.shutdown(wait=True)
        server.destroy();node.destroy_node();source.destroy_node()
        rclpy.shutdown(context=context)
