"""Exact path collision checks with broad phase and fixed-pair reuse."""

import numpy as np


class PathCollisionChecker:
    """Use unchanged geometry/pairs and reuse only invariant checks within a plan.

    Both objects of a fixed pair have no ancestor in the 20 controlled joints.
    Those pairs are checked on the first sample of EVERY plan. Subsequent
    samples reuse the result only while their actual world placements, active
    flags and security margins are identical. Moving pairs remain checked at
    every path sample. No pair is removed from the model.
    """

    def __init__(self, checker, pin, joint_indices):
        self.original, self.robot, self.pin = checker, checker.robot, pin
        self.indices = np.asarray(joint_indices, dtype=int)
        manager_type = getattr(pin, "BroadPhaseManager_DynamicAABBTreeCollisionManager", None)
        self.manager = (None if manager_type is None else manager_type(
            self.robot.model, self.robot.collision_model, self.robot.collision_data))
        controlled = set(int(i) for i in self.indices)
        model = self.robot.model
        affected = [False] * model.njoints
        for joint_id in range(1, model.njoints):
            joint = model.joints[joint_id]
            affected[joint_id] = affected[model.parents[joint_id]] or any(
                i in controlled for i in range(joint.idx_q, joint.idx_q + joint.nq))
        self.fixed_geometries = tuple(i for i, obj in enumerate(
            self.robot.collision_model.geometryObjects) if not affected[obj.parentJoint])
        fixed = set(self.fixed_geometries)
        self.fixed_pairs = tuple(i for i, pair in enumerate(
            self.robot.collision_model.collisionPairs)
            if pair.first in fixed and pair.second in fixed)
        self._cache_enabled = False
        self._fixed_signature = None
        self.full_checks = self.reused_checks = 0

    def begin_plan(self):
        self._cache_enabled = True
        self._fixed_signature = None
        self.full_checks = self.reused_checks = 0

    def end_plan(self):
        self._cache_enabled = False
        self._fixed_signature = None

    def _signature(self):
        data, geometry = self.robot.collision_data, self.robot.collision_model
        placements = tuple(data.oMg[i].homogeneous.tobytes() for i in self.fixed_geometries)
        enabled = tuple(not geometry.geometryObjects[i].disableCollision for i in self.fixed_geometries)
        active = tuple(bool(data.activeCollisionPairs[i]) for i in self.fixed_pairs)
        margins = tuple(float(data.collisionRequests[i].security_margin) for i in self.fixed_pairs)
        return placements, enabled, active, margins

    def _perform_collision_check(self, q):
        q = np.asarray(q, dtype=float)
        if q.shape != (len(self.indices),) or not np.isfinite(q).all():
            raise ValueError("invalid full joint configuration for collision check")
        full = self.robot.data.q.copy()
        full[self.indices] = q
        self.robot.data.q = full
        data = self.robot.collision_data
        self.pin.updateGeometryPlacements(
            self.robot.model, self.robot.data, self.robot.collision_model, data, full)
        signature = self._signature() if self._cache_enabled else None
        reuse = self._cache_enabled and signature == self._fixed_signature
        disabled = []
        try:
            if reuse:
                for index in self.fixed_pairs:
                    if data.activeCollisionPairs[index]:
                        data.deactivateCollisionPair(index)
                        disabled.append(index)
                self.reused_checks += 1
            else:
                self.full_checks += 1
            if self.manager is None:
                collision = self.pin.computeCollisions(self.robot.collision_model, data, True)
            else:
                self.manager.update()
                collision = self.pin.computeCollisions(self.manager, True)
        finally:
            # Exceptions, a rejected path, and early collision return all restore
            # every original active pair before the checker can be reused.
            for index in disabled:
                data.activateCollisionPair(index)
        if self._cache_enabled:
            self._fixed_signature = None if collision else signature
        return bool(collision)

    def shutdown(self):
        self.original.shutdown()

    def status(self):
        return {"backend": "full_pairs" if self.manager is None else "dynamic_aabb_tree",
                "geometry_objects": len(self.robot.collision_model.geometryObjects),
                "configured_pairs": len(self.robot.collision_model.collisionPairs),
                "fixed_pairs": len(self.fixed_pairs), "full_checks": self.full_checks,
                "reused_fixed_pair_checks": self.reused_checks}
