"""Reuse Cartesian IK and validate insertion bounds at every path sample."""

from .cartesian_force_safety_ik import CartesianTcpPlanner
from .peg_insertion_core import InsertionSettings, PegInsertionController


class PegInsertionPlanner(CartesianTcpPlanner):
    def __init__(self, node, q20, parameters, config):
        super().__init__(node, q20, parameters, config)
        self._insertion_bounds = PegInsertionController(
            InsertionSettings.from_parameters(parameters), config)

    def validate_path_pose(self, left, reference, direction):
        self._insertion_bounds.reference = reference
        self._insertion_bounds.validate_pose(left)
