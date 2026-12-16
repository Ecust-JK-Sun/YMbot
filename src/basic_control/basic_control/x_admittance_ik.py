"""Offline IK/path validation for the left TCP; never publishes robot commands."""

from importlib import import_module
import os
import sys
import time

import numpy as np

from .x_admittance_core import JOINTS, angle_between, vector
from .x_admittance_collision import PathCollisionChecker


class JointSegmentLimitError(ValueError):
    """A solved pose needs a shorter segment before path checks can proceed."""


def check_ik_dependencies(*, backend="casadi", collision_check_enabled=True):
    """Import the actual IK stack without building models or commanding hardware."""
    if backend not in ("casadi", "pybullet"):
        raise ValueError(f"unknown ik_backend: {backend}")
    names = ["pinocchio"]
    if collision_check_enabled:
        names.append("ik_solver_pkg.robot_control.ymbot_collisionchecker")
    names.append("basic_control.pybullet_control" if backend == "pybullet" else
                 "ik_solver_pkg.robot_control.ymbot_ikf_waypoint_gripper")
    for name in names:
        try:
            import_module(name)
        except (ImportError, OSError) as exc:
            raise RuntimeError(
                f"IK dependency check failed importing {name}: {exc}. "
                f"Current Python: {sys.executable}. "
                "Run conda activate lerobot, source /opt/ros/jazzy/setup.bash "
                "and the workspace install/setup.bash, then restart the program."
            ) from exc


class DisabledCollisionChecker:
    """Explicit user-selected bypass; no collision geometry is loaded."""

    def _perform_collision_check(self, q):
        return False

    def status(self):
        return {"enabled": False, "backend": "disabled_by_configuration"}

    def shutdown(self):
        pass


class LeftTcpPlanner:
    """Keep non-left joints at feedback; check the positions-only joint segment."""

    def __init__(self, node, q20, parameters, config):
        # Imports stay out of the read-only preview and pure control kernel.
        import pinocchio as pin
        from ament_index_python.packages import get_package_share_directory

        self.pin, self.p, self.config = pin, parameters, config
        self.backend = parameters.get("ik_backend", "casadi")
        if self.backend not in ("casadi", "pybullet"):
            raise ValueError(f"unknown ik_backend: {self.backend}")
        self.locked_body_neck = np.asarray(q20[14:], dtype=float).copy()
        self.last_diagnostics = None
        self.solve_sequence = 0
        self.timing_callback = None
        description = get_package_share_directory("ymbot_d_description")
        urdf_path = os.path.join(description, "urdf", "ymbot_d.urdf")
        if parameters.get("collision_check_enabled", True):
            from ik_solver_pkg.robot_control.ymbot_collisionchecker import CollisionChecker
            checker = CollisionChecker(
                node=node, urdf_path=urdf_path,
                srdf_path=os.path.join(description, "srdf", "ymbot_d.srdf"),
                init_positions=q20,
            )
            checker.shutdown()
            self.model = checker.robot.model
        else:
            checker = None
            self.model = pin.buildModelFromUrdf(urdf_path)
        self.data = self.model.createData()
        self.indices = []
        for name in JOINTS:
            if not self.model.existJointName(name):
                raise ValueError(f"required URDF joint missing: {name}")
            self.indices.append(self.model.joints[self.model.getJointId(name)].idx_q)
        self.checker = (PathCollisionChecker(checker, pin, self.indices)
                        if checker is not None else DisabledCollisionChecker())
        self.frames = []
        for name in ("base_link", "left_gripper_link", "right_gripper_link"):
            if not self.model.existFrame(name):
                raise ValueError(f"required URDF frame missing: {name}")
            self.frames.append(self.model.getFrameId(name))
        if self.backend == "pybullet":
            from .pybullet_control import ym_ikFast
            self.ik = ym_ikFast("left", load_geometry=False)
            self.body_frame = self.model.getFrameId("Body_Link5")
            self.flange_frame = self.model.getFrameId("Left_Arm_Link8")
            self.pin.framesForwardKinematics(self.model, self.data, self.configuration(q20))
            self.flange_to_tcp = (
                self.data.oMf[self.flange_frame].inverse() * self.data.oMf[self.frames[1]]
            ).homogeneous.copy()
        else:
            self._initialize_casadi(q20, parameters)

    def _initialize_casadi(self, q20, parameters):
        from ik_solver_pkg.robot_control.ymbot_ikf_waypoint_gripper import YmbotArmIKWaypointGripper
        for name, value in {
            "YMBOT_IK_ENABLE_AXIS_TR": "0",
            "YMBOT_IK_TRANSLATION_WEIGHT": "5000.0",
            # Larger translational corrections must still satisfy the 1 mrad
            # orientation validator instead of trading rotation for smoothness.
            "YMBOT_IK_ROTATION_WEIGHT": "500.0",
            "YMBOT_IK_ROTATION_COST": "chordal",
            # Absolute joint regularization can rearrange the redundant elbow
            # even for a micrometre TCP step. Penalize change from feedback.
            "YMBOT_IK_REGULARIZATION_WEIGHT": "0.0",
            "YMBOT_IK_SMOOTH_WEIGHT": "1.0",
            "YMBOT_IK_IPOPT_MAX_ITER": str(parameters["ik_max_iterations"]),
        }.items():
            os.environ[name] = value
        self.ik = YmbotArmIKWaypointGripper(init_positions=q20, Visualization=False)
        if self.ik.reduced_robot.model.frames[self.ik.L_hand_id].name != "left_gripper_link":
            raise ValueError("IK did not select left_gripper_link")

    def close(self):
        self.checker.shutdown()
        if self.backend == "pybullet":
            self.ik.close()

    def _solve_ik(self, targets, q20):
        if self.backend == "casadi":
            return self.ik.solve_ik(*targets, current_lr_arm_motor_q=q20[:14].copy())[0]
        # PyBullet's fixed-body model expects Body_Link5 -> Left_Arm_Link8.
        # The public target remains base_link -> left_gripper_link.
        locked = q20.copy()
        locked[14:] = self.locked_body_neck
        self.pin.framesForwardKinematics(self.model, self.data, self.configuration(locked))
        base_to_body = (self.data.oMf[self.frames[0]].inverse()
                        * self.data.oMf[self.body_frame]).homogeneous.copy()
        body_target = np.linalg.inv(base_to_body) @ targets[0] @ np.linalg.inv(self.flange_to_tcp)
        from .pybullet_control import Rot2Quat
        values = self.ik.calcIk(
            body_target[:3, 3], Rot2Quat(body_target[:3, :3]), q20[:7].copy(),
            max_iterations=self.p.get("pybullet_max_iterations", 800),
            residual_threshold=self.p.get("pybullet_residual_threshold", 1e-6),
            step_simulation=False,
        )
        result = q20[:14].copy()
        result[:7] = [values[self.ik.getIkIndex(i)] for i in self.ik.armJointIndices]
        return result

    def configuration(self, q20):
        q = self.pin.neutral(self.model)
        q[self.indices] = vector(q20, 20, "full joint feedback")
        return q

    def forward(self, q20):
        q = self.configuration(q20)
        self.pin.framesForwardKinematics(self.model, self.data, q)
        base = self.data.oMf[self.frames[0]].inverse()
        return tuple((base * self.data.oMf[index]).homogeneous.copy()
                     for index in self.frames[1:])

    def verify_model_feedback(self, snapshot):
        model_poses = self.forward(snapshot["q"])
        for index, (side, actual, expected) in enumerate(zip(
                ("left", "right"), model_poses,
                (snapshot["left"], snapshot["right"]))):
            position_error = float(np.linalg.norm(actual[:3, 3] - expected[:3, 3]))
            rotation_error = angle_between(actual[:3, :3], expected[:3, :3])
            if (position_error > self.p["ik_position_tolerance_m"]
                    or rotation_error > self.p["ik_orientation_tolerance_rad"]):
                joint_stamps = snapshot.get("joint_stamps", ())
                tf_stamp = snapshot.get("feedback_tf_stamps", (None, None))[index]
                raise ValueError(
                    f"URDF FK and feedback TF disagree: arm={side}, "
                    f"position_error={position_error * 1000:.6g} mm "
                    f"(limit {self.p['ik_position_tolerance_m'] * 1000:g} mm), "
                    f"orientation_error={rotation_error:.6g} rad "
                    f"(limit {self.p['ik_orientation_tolerance_rad']:g} rad); "
                    f"joint_stamp_ns={max(joint_stamps) if joint_stamps else None}, "
                    f"tcp_tf_stamp_ns={tf_stamp}")
        return model_poses

    def plan(self, snapshot, target, reference, direction):
        started = time.monotonic()
        diagnostics = {
            "outcome": "planning", "stage": "feedback_validation",
            "ik_backend": self.backend,
            "collision_check_enabled": self.p.get("collision_check_enabled", True),
            "force_stamp_ns": snapshot.get("force_stamp"),
            "joint_stamp_ns": max(snapshot.get("joint_stamps", (0,))),
            "feedback_q_rad": snapshot["q"].tolist(),
            "feedback_left_base_pose": snapshot["left"].tolist(),
            "target_base_pose": target.tolist(),
            "right_target_base_pose": snapshot["right"].tolist(),
            "reference_base_pose": reference.tolist(),
            "locked_body_neck_delta_rad": (snapshot["q"][14:] - self.locked_body_neck).tolist(),
        }
        if isinstance(self.checker, PathCollisionChecker):
            self.checker.begin_plan()
            diagnostics["collision_check"] = self.checker.status()
        self._record_diagnostics(diagnostics)
        try:
            goal = self._validated_plan(snapshot, target, reference, direction, diagnostics)
            diagnostics.update(outcome="validated", stage="complete")
            return goal
        except Exception as exc:
            diagnostics.update(outcome="failed", error=str(exc))
            raise
        finally:
            diagnostics["total_duration_sec"] = time.monotonic() - started
            if isinstance(self.checker, PathCollisionChecker):
                self.checker.end_plan()
                diagnostics["collision_check"] = self.checker.status()
            self._record_diagnostics(diagnostics)

    def _record_diagnostics(self, diagnostics):
        self.last_diagnostics = diagnostics.copy()
        callback = getattr(self, "diagnostics_callback", None)
        if callback is not None:
            callback(self.last_diagnostics)

    def _validated_plan(self, snapshot, target, reference, direction, diagnostics):
        feedback_poses = self.verify_model_feedback(snapshot)
        q20 = snapshot["q"].copy()
        # The reduced solver freezes body/neck at initialization. Express each
        # target in that model's coordinates before solving, while preserving
        # the ACTUAL body/neck feedback for every FK/collision/path check below.
        # Upstream body motion is a rigid transform of each arm's whole chain.
        locked_q = q20.copy()
        locked_q[14:] = self.locked_body_neck
        locked_poses = self.forward(locked_q)
        desired_poses = (target, snapshot["right"])
        feedback_relative = self.p.get("feedback_relative_targets", False)
        if feedback_relative:
            # The accepted FK/TF discrepancy can exceed a small motion trigger.
            # Anchor the requested delta at measured feedback, after the original
            # consistency check. A constant model bias must not reverse a small
            # positive request or cause endless no-op goals.
            desired_poses = tuple(
                model_pose @ np.linalg.inv(measured) @ desired
                for model_pose, measured, desired in zip(
                    feedback_poses, (snapshot["left"], snapshot["right"]), desired_poses))
        model_to_feedback = (snapshot["left"] @ np.linalg.inv(feedback_poses[0])
                             if feedback_relative else None)
        solver_targets = tuple(
            locked @ np.linalg.inv(actual) @ desired
            for locked, actual, desired in zip(
                locked_poses, feedback_poses, desired_poses))
        diagnostics.update(solver_left_target_locked_model=solver_targets[0].tolist(),
                           solver_right_target_locked_model=solver_targets[1].tolist(),
                           feedback_relative_targets=feedback_relative,
                           model_left_target_base_pose=desired_poses[0].tolist())
        diagnostics["stage"] = "solving_ik"
        self._record_diagnostics(diagnostics)
        solve_started = time.monotonic()
        self.solve_sequence += 1
        if self.backend == "pybullet":
            self.ik.last_ik_duration_sec = None
        outcome = "failed"
        try:
            q14 = self._solve_ik(solver_targets, q20)
            outcome = "solved"
        finally:
            elapsed = time.monotonic() - solve_started
            diagnostics["ik_duration_sec"] = elapsed
            diagnostics["ik_solve_sequence"] = self.solve_sequence
            native_duration = (getattr(self.ik, "last_ik_duration_sec", None)
                               if self.backend == "pybullet" else elapsed)
            diagnostics["ik_solver_duration_sec"] = native_duration
            if self.timing_callback is not None:
                self.timing_callback(dict(stage="ik", sequence=self.solve_sequence,
                                          duration_sec=elapsed, backend=self.backend,
                                          solver_ms=(None if native_duration is None
                                                     else native_duration*1000),
                                          outcome=outcome))
        q14 = vector(q14, 14, "IK solution")
        # The right-arm IK solution is deliberately NOT sent to a controller.
        # FK/collisions below use the right arm's actual joint positions.
        goal = q20.copy()
        goal[:7] = q14[:7]
        delta = goal[:7] - q20[:7]
        diagnostics.update(stage="joint_path_validation", goal_left_q_rad=goal[:7].tolist(),
                           max_joint_step_rad=float(np.max(np.abs(delta))))
        self._record_diagnostics(diagnostics)
        largest = int(np.argmax(np.abs(delta)))
        step = float(abs(delta[largest]))
        if step > self.p["max_joint_step_rad"]:
            raise JointSegmentLimitError(
                f"IK joint step too large: joint={JOINTS[largest]}, "
                f"step={step:.6g} rad (limit {self.p['max_joint_step_rad']:g} rad)")
        speed = step / self.p["trajectory_horizon_sec"]
        if speed > self.p["max_joint_speed_rad_s"]:
            raise JointSegmentLimitError(
                f"joint segment speed limit: joint={JOINTS[largest]}, "
                f"speed={speed:.6g} rad/s (limit {self.p['max_joint_speed_rad_s']:g} rad/s)")
        path_started = time.monotonic()
        for fraction in np.linspace(0., 1., self.p["path_samples"]):
            check = q20.copy()
            check[:7] += delta * fraction
            full = self.configuration(check)
            controlled = self.indices[:7]
            if (np.any(full[controlled] < self.model.lowerPositionLimit[controlled])
                    or np.any(full[controlled] > self.model.upperPositionLimit[controlled])):
                raise ValueError("left joint position limit")
            if (self.p.get("collision_check_enabled", True)
                    and self.checker._perform_collision_check(check)):
                raise ValueError("robot self-collision on joint segment")
            left, _ = self.forward(check)
            self.validate_path_pose(left, reference, direction)
            if feedback_relative:
                self.validate_path_pose(model_to_feedback @ left, reference, direction)
        diagnostics["path_validation_duration_sec"] = time.monotonic() - path_started
        left, _ = self.forward(goal)
        evaluated = model_to_feedback @ left if feedback_relative else left
        position_error = float(np.linalg.norm(evaluated[:3, 3] - target[:3, 3]))
        orientation_error = angle_between(evaluated[:3, :3], target[:3, :3])
        if feedback_relative:
            diagnostics["goal_left_feedback_aligned_pose"] = evaluated.tolist()
        diagnostics.update(stage="tcp_target_validation", goal_left_base_pose=left.tolist(),
                           position_error_m=position_error, orientation_error_rad=orientation_error,
                           position_tolerance_m=self.p["ik_position_tolerance_m"],
                           orientation_tolerance_rad=self.p["ik_orientation_tolerance_rad"])
        if (position_error > self.p["ik_position_tolerance_m"]
                or orientation_error > self.p["ik_orientation_tolerance_rad"]):
            raise ValueError(
                f"IK TCP target error: position_error={position_error * 1000:.6g} mm "
                f"(limit {self.p['ik_position_tolerance_m'] * 1000:g} mm), "
                f"orientation_error={orientation_error:.6g} rad "
                f"(limit {self.p['ik_orientation_tolerance_rad']:g} rad); "
                f"max_locked_body_neck_delta={np.max(np.abs(q20[14:] - self.locked_body_neck)):.6g} rad")
        # Reject singular configurations rather than using an unbounded inverse.
        jacobian = self.pin.computeFrameJacobian(
            self.model, self.data, self.configuration(goal), self.frames[1],
            self.pin.ReferenceFrame.LOCAL_WORLD_ALIGNED,
        )
        columns = [self.model.joints[self.model.getJointId(name)].idx_v
                   for name in JOINTS[:7]]
        minimum = np.linalg.svd(jacobian[:, columns], compute_uv=False)[-1]
        diagnostics["min_jacobian_singular_value"] = float(minimum)
        if minimum < self.p["min_jacobian_singular_value"]:
            raise ValueError("left TCP Jacobian near singularity")
        return goal[:7].copy()

    def validate_path_pose(self, left, reference, direction):
        relative = left[:3, 3] - reference[:3, 3]
        axial = float(direction @ relative)
        lateral = np.linalg.norm(relative - direction * axial)
        if abs(axial) >= self.config.max_displacement_m:
            raise ValueError("joint interpolation exceeds axial travel")
        if (lateral > self.config.max_lateral_error_m
                or angle_between(left[:3, :3], reference[:3, :3])
                > self.config.max_orientation_error_rad):
            raise ValueError("joint interpolation leaves the fixed TCP line/posture")
