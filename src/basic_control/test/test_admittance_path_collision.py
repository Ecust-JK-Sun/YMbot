"""Collision equivalence and cache invalidation using real Pinocchio/Coal."""

from pathlib import Path
from types import SimpleNamespace
import sys

import numpy as np
import pytest

pin = pytest.importorskip("pinocchio")
coal = pytest.importorskip("coal")
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from basic_control.x_admittance_collision import PathCollisionChecker  # noqa: E402


@pytest.fixture
def checker():
    model = pin.Model()
    data = model.createData()
    data.q = np.zeros(model.nq)
    geometry = pin.GeometryModel()
    for name, x in (("first", 0.), ("second", 3.), ("unconfigured_overlap", .1)):
        geometry.addGeometryObject(pin.GeometryObject(
            name, 0, pin.SE3(np.eye(3), np.array([x, 0., 0.])), coal.Box(1., 1., 1.)))
    geometry.addCollisionPair(pin.CollisionPair(0, 1))
    robot = SimpleNamespace(model=model, data=data, collision_model=geometry,
                            collision_data=pin.GeometryData(geometry))
    original = SimpleNamespace(robot=robot, shutdown=lambda: None)
    return PathCollisionChecker(original, pin, [])


def baseline(checker):
    r = checker.robot
    pin.updateGeometryPlacements(r.model, r.data, r.collision_model, r.collision_data, r.data.q)
    return bool(pin.computeCollisions(r.collision_model, r.collision_data, False))


def test_invariant_checks_are_reused_but_every_new_plan_checks_all_pairs(checker):
    checker.begin_plan()
    for _ in range(9):
        assert not checker._perform_collision_check(np.zeros(0))
    assert checker.full_checks == 1 and checker.reused_checks == 8
    assert list(checker.robot.collision_data.activeCollisionPairs) == [True]
    checker.end_plan()
    checker.begin_plan()
    assert not checker._perform_collision_check(np.zeros(0))
    assert checker.full_checks == 1 and checker.reused_checks == 0


def test_changed_world_placement_cannot_reuse_clear_collision_result(checker):
    checker.begin_plan()
    assert not checker._perform_collision_check(np.zeros(0))
    checker.robot.collision_model.geometryObjects[1].placement.translation = np.array([.2, 0., 0.])
    assert baseline(checker)
    assert checker._perform_collision_check(np.zeros(0))
    assert checker.full_checks == 2
    assert list(checker.robot.collision_data.activeCollisionPairs) == [True]


def test_changed_security_margin_invalidates_fixed_pair_result(checker):
    checker.robot.collision_model.geometryObjects[1].placement.translation = np.array([1.2, 0., 0.])
    checker.begin_plan()
    assert not checker._perform_collision_check(np.zeros(0))
    checker.robot.collision_data.collisionRequests[0].security_margin = .25
    assert baseline(checker)
    assert checker._perform_collision_check(np.zeros(0))


def test_active_and_disabled_geometry_flags_are_respected(checker):
    r = checker.robot
    r.collision_model.geometryObjects[1].placement.translation = np.array([.1, 0., 0.])
    assert checker._perform_collision_check(np.zeros(0))
    r.collision_data.deactivateCollisionPair(0)
    assert not checker._perform_collision_check(np.zeros(0))
    r.collision_data.activateCollisionPair(0)
    r.collision_model.geometryObjects[1].disableCollision = True
    assert not checker._perform_collision_check(np.zeros(0))


def test_exception_restores_all_temporarily_deactivated_pairs(checker):
    checker.begin_plan()
    assert not checker._perform_collision_check(np.zeros(0))
    def fail():
        raise RuntimeError("broadphase update failed")
    checker.manager = SimpleNamespace(update=fail)
    with pytest.raises(RuntimeError, match="broadphase"):
        checker._perform_collision_check(np.zeros(0))
    assert list(checker.robot.collision_data.activeCollisionPairs) == [True]


def test_random_rotations_and_contacts_match_complete_collision_checks(checker):
    rng = np.random.default_rng(7)
    outcomes = set()
    checker.begin_plan()
    try:
        for _ in range(100):
            placement = pin.SE3(pin.exp3(rng.normal(0., 1., 3)), rng.uniform(-2., 2., 3))
            checker.robot.collision_model.geometryObjects[1].placement = placement
            expected = baseline(checker)
            assert checker._perform_collision_check(np.zeros(0)) == expected
            outcomes.add(expected)
    finally:
        checker.end_plan()
    assert outcomes == {False, True}
