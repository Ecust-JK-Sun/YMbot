"""Validate Cartesian targets, subdividing poses that exceed joint segment limits."""

import numpy as np

from .cartesian_force_safety_core import (
    matrix_to_rotvec, rotvec_to_matrix, validate_workspace,
)
from .x_admittance_ik import JointSegmentLimitError, LeftTcpPlanner


class CartesianTcpPlanner(LeftTcpPlanner):
    # Bounded backtracking: original target, then 1/2, 1/4, ..., 1/32.
    MAX_TARGET_ATTEMPTS = 6

    def _validated_plan(self, snapshot, target, reference, direction, diagnostics):
        # An invalid final target must never be hidden by a valid intermediate pose.
        validate_workspace(target, reference, self.config)
        requested = target.copy()
        actual = snapshot["left"]
        translation = requested[:3, 3] - actual[:3, 3]
        rotation = matrix_to_rotvec(requested[:3, :3] @ actual[:3, :3].T)
        initial_diagnostics = diagnostics.copy()
        attempts = []
        last_error = None
        position_tolerance = self.p.get("holding_position_tolerance_m", self.p["ik_position_tolerance_m"])
        orientation_tolerance = self.p.get("holding_orientation_tolerance_rad", self.p["ik_orientation_tolerance_rad"])
        for attempt in range(self.MAX_TARGET_ATTEMPTS):
            fraction = .5 ** attempt
            if attempt and (
                    np.linalg.norm(translation) * fraction <= position_tolerance
                    and np.linalg.norm(rotation) * fraction <= orientation_tolerance):
                # Never report success by shrinking an unreachable request into
                # the holding tolerance and returning a no-op indefinitely.
                break
            effective = requested.copy()
            if attempt:
                effective[:3, 3] = actual[:3, 3] + fraction * translation
                effective[:3, :3] = rotvec_to_matrix(fraction * rotation) @ actual[:3, :3]
            diagnostics.clear()
            diagnostics.update(initial_diagnostics)
            diagnostics.update(
                requested_target_base_pose=requested.tolist(),
                target_base_pose=effective.tolist(),
                target_subdivision={"fraction": fraction, "attempts": attempts},
            )
            try:
                goal = super()._validated_plan(
                    snapshot, effective, reference, direction, diagnostics)
            except JointSegmentLimitError as exc:
                # Retry only solved targets exceeding step/speed limits. Model,
                # collision, workspace, residual and singularity failures remain faults.
                last_error = exc
                attempts.append({"fraction": fraction, "outcome": "joint_limit",
                                 "error": str(exc),
                                 "max_joint_step_rad": diagnostics.get("max_joint_step_rad")})
            else:
                attempts.append({"fraction": fraction, "outcome": "validated",
                                 "max_joint_step_rad": diagnostics["max_joint_step_rad"]})
                return goal
        raise JointSegmentLimitError(
            f"{last_error}; no valid intermediate target above holding tolerance "
            f"within {self.MAX_TARGET_ATTEMPTS} attempts") from last_error

    def validate_path_pose(self, left, reference, direction):
        validate_workspace(left, reference, self.config)
