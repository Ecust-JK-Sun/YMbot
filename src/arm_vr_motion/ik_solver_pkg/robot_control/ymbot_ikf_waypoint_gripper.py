"""Waypoint IK variant whose end-effector frames are the gripper links.

This module intentionally leaves ``ymbot_ikf_waypoint.py`` unchanged.  It
reuses the original solver implementation and only changes frame selection
before the Pinocchio/CasADi optimization model is constructed.
"""

from ik_solver_pkg.robot_control.ymbot_ikf_waypoint import YmbotArmIKWaypoint


class YmbotArmIKWaypointGripper(YmbotArmIKWaypoint):
    """Use ``left_gripper_link`` and ``right_gripper_link`` as IK targets."""

    @staticmethod
    def _resolve_ee_frame_id(
        model,
        side,
        preferred_frame_names,
        fallback_joint_name,
        fallback_frame_name,
    ):
        gripper_frame_names = {
            "left": "left_gripper_link",
            "right": "right_gripper_link",
        }

        gripper_frame = gripper_frame_names.get(side)
        candidates = []
        if gripper_frame is not None:
            candidates.append(gripper_frame)

        for frame_name in preferred_frame_names:
            if frame_name not in candidates:
                candidates.append(frame_name)

        return YmbotArmIKWaypoint._resolve_ee_frame_id(
            model=model,
            side=side,
            preferred_frame_names=candidates,
            fallback_joint_name=fallback_joint_name,
            fallback_frame_name=fallback_frame_name,
        )
