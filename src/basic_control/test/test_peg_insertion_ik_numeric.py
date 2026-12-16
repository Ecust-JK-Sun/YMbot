"""Real CasADi/URDF insertion IK; offline, no ROS context or motion clients."""

from dataclasses import fields
import logging
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip("pinocchio.casadi")
pytest.importorskip("casadi")

from basic_control.admittance_node import DEFAULTS
from basic_control.cartesian_force_safety_core import CartesianSafetyConfig, rotvec_to_matrix
from basic_control.peg_insertion_ik import PegInsertionPlanner
from basic_control.x_admittance_core import angle_between
from test_peg_insertion_core import profile

START=np.array([
    .125595,.430761,-.390398,-.910130,-.035473,.780125,-.177367,
    -.127608,-.426638,.380140,.930263,.038254,.751459,.181393,
    -.634589,1.527749,.767662,.028475,0.,-.959984,
])


@pytest.fixture(scope="module")
def planner():
    p={**DEFAULTS,**profile()}
    safety=CartesianSafetyConfig(**{f.name:p[f.name] for f in fields(CartesianSafetyConfig)
                                  if f.name in p})
    node=SimpleNamespace(get_logger=lambda:logging.getLogger("offline_insertion_ik"))
    result=PegInsertionPlanner(node,START,p,safety)
    yield result
    result.close()


@pytest.mark.parametrize("axis",range(6))
def test_six_axis_small_corrections_use_existing_solver(planner,axis):
    left,right=planner.forward(START);target=left.copy()
    if axis==2:target[2,3]-=.0002
    elif axis<3:target[axis,3]+=.0002
    else:
        r=np.zeros(3);r[axis-3]=.0005
        target[:3,:3]=rotvec_to_matrix(r) @ left[:3,:3]
    goal=planner.plan({"q":START.copy(),"left":left,"right":right},target,left,None)
    q=START.copy();q[:7]=goal
    actual,actual_right=planner.forward(q)
    assert np.linalg.norm(actual[:3,3]-target[:3,3]) < .00005
    assert angle_between(actual[:3,:3],target[:3,:3]) < .001
    np.testing.assert_array_equal(q[7:],START[7:])
    np.testing.assert_allclose(actual_right,right,atol=1e-12)


def test_minus_z_path_inside_maximum_stroke_with_alignment_corrections(planner):
    reference,_=planner.forward(START)
    q=START.copy()
    # Leave room for numerical IK residual below the strict 45 mm guard.
    for depth in np.linspace(.0005,.044,88):
        left,right=planner.forward(q)
        target=reference.copy();target[2,3]-=depth
        target[0,3]+=.001*depth/.045;target[1,3]-=.0005*depth/.045
        target[:3,:3]=rotvec_to_matrix([0.,.01*depth/.045,0.]) @ reference[:3,:3]
        goal=planner.plan({"q":q.copy(),"left":left,"right":right},target,reference,None)
        q[:7]=goal
        assert planner.last_diagnostics["outcome"]=="validated"
        assert planner.last_diagnostics["max_joint_step_rad"] <= planner.p["max_joint_step_rad"]
    actual,_=planner.forward(q)
    assert reference[2,3]-actual[2,3]==pytest.approx(.044,abs=.00005)
    assert planner.p["collision_check_enabled"] is False
