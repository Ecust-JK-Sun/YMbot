# JTC 4.23.0: preempted goal result backport

Base source: [ros2_controllers 4.23.0](https://github.com/ros-controls/ros2_controllers/tree/4.23.0/joint_trajectory_controller).
The package version and public C++ interfaces remain 4.23.0-compatible.

The implementation of `preempt_active_goal()` follows the official fix visible at
[commit 3c23b1b453a39ac98437a2e65503dc7f2885abb7](https://github.com/ros-controls/ros2_controllers/blob/3c23b1b453a39ac98437a2e65503dc7f2885abb7/joint_trajectory_controller/src/joint_trajectory_controller.cpp#L2170).
This is a pinned reference containing the fix, not a claim that this commit first introduced it.

When a new action replaces the executing goal, mark the old goal aborted with
`INVALID_GOAL` and call `runNonRealtime()` immediately. Otherwise the old monitor
timer is replaced before it sends the result, and buffered references can keep
the old goal alive in CANCELING after a subsequent stop. Explicit cancellation
of the current goal retains CANCELED semantics and the existing hold behavior.

The Python ActionStream already ignores superseded results while requiring every
owned goal to finish before confirming a stop. Its cancellation fences, asynchronous
goal submission, joint stability check, and 3-second insertion stop timeout are unchanged.

Build adaptations: use standard compiler warnings when ros2_control_cmake is absent
from the installed Jazzy 4.28.1 development environment; install this note and the
Apache-2.0 license. Runtime controller parameters are unchanged.

Regression: `TestTrajectoryActions.preempted_goal_returns_result_before_monitor_replacement`
retains the old goal in the RT buffer, replaces its monitor before it can tick,
checks the old ABORTED/INVALID_GOAL result, and checks that cancelling the replacement
still returns CANCELED. The isolated fake-hardware reproduction also exercises the
real Python ActionStream and installed controller plugin.

Build from the workspace root:

```bash
bash scripts/build_jtc_cancel_fix.sh
```

The build script selects the system toolchain, fmt and Boost and checks runtime
dependencies to avoid mixing Conda libraries into the controller plugin.
The new shared library is loaded only by a newly started controller manager after
`source install/setup.bash`. Restarting just the insertion Python does not replace
the controller plugin or clear an orphaned goal in the old controller manager.
