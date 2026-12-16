#!/usr/bin/env python3
"""Existing x_axis_admittance entry, now running six-axis compliant force safety.

The ROS node name and start/stop/reset services remain x_axis_admittance.
Control gains and semantics are documented in README_X_AXIS_ADMITTANCE.md.
"""

from pathlib import Path
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from basic_control.cartesian_force_safety import CartesianForceSafety  # noqa: E402
from basic_control.admittance_node import main as run_node  # noqa: E402


XAxisAdmittance = CartesianForceSafety
DEFAULTS = CartesianForceSafety.DEFAULT_PARAMETERS


def main(args=None):
    run_node(args, node_type=XAxisAdmittance)


if __name__ == "__main__":
    main()
