"""Quasi-static sweep of a leg through its stroke.

With the foot on the ground and the trunk on its rail, a leg has exactly one
degree of freedom, so its whole motion is a function of the crank angle. The
sweep steps the crank from start to end and records what the geometry does.
That is enough to judge a design (does it assemble, how well does it transmit
force, does it fit in the box) without running any dynamics.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .assembly import AssemblyError, assemble
from .constraints import CoordinateLock
from .legs import Leg


@dataclass
class StrokeSweep:
    """Row k belongs to crank_angle[k]. Only the first `n_reached` rows are
    valid; `completed` is False if the leg could not be assembled further."""

    crank_angle: np.ndarray
    n_reached: int
    q: np.ndarray                   # (n, n_coords)
    velocity: np.ndarray            # (n, n_coords) dq / d(crank travel)
    trunk_height: np.ndarray        # hip height above the ground, m
    foot_x: np.ndarray              # horizontal foot position, m
    leverage: np.ndarray            # d(trunk height) / d(crank travel), m/rad
    transmission_sine: np.ndarray   # (n, n_pairs) |sin| of the angle between link pairs
    joints: np.ndarray              # (n, n_joints, 2) joint positions relative to the hip

    @property
    def completed(self) -> bool:
        return self.n_reached == self.crank_angle.size


def stroke_velocity(leg: Leg, q: np.ndarray) -> np.ndarray:
    """dq / d(crank travel): how every coordinate moves per radian of crank
    rotation in the drive direction."""
    lock = CoordinateLock(leg.crank, "theta", 0.0)
    jac = leg.model.jacobian(q, extra=(lock,))
    rhs = np.zeros(jac.shape[0])
    rhs[-1] = leg.drive_direction
    return np.linalg.lstsq(jac, rhs, rcond=None)[0]


def sweep_stroke(leg: Leg, n_steps: int = 31) -> StrokeSweep:
    """Step the crank from start to end, re-assembling the leg at every step
    from the previous pose so that it stays on its assembly branch."""
    model = leg.model
    angles = np.linspace(leg.crank_start, leg.crank_end, n_steps)
    i_trunk_y = 3 * leg.trunk.index + 1
    n_pairs, n_joints = len(leg.transmission_pairs), len(leg.joints)

    q_all = np.full((n_steps, model.n_coords), np.nan)
    velocity = np.full((n_steps, model.n_coords), np.nan)
    trunk_height = np.full(n_steps, np.nan)
    foot_x = np.full(n_steps, np.nan)
    leverage = np.full(n_steps, np.nan)
    transmission = np.full((n_steps, n_pairs), np.nan)
    joints = np.full((n_steps, n_joints, 2), np.nan)

    q = leg.q0
    n_reached = 0
    for k, angle in enumerate(angles):
        try:
            q = assemble(model, q, extra=(CoordinateLock(leg.crank, "theta", angle),),
                         tol=1e-11, max_iter=20)
        except (AssemblyError, np.linalg.LinAlgError):
            break
        hip = q[3 * leg.trunk.index : 3 * leg.trunk.index + 2]
        q_all[k] = q
        trunk_height[k] = q[i_trunk_y]
        foot_x[k] = leg.foot.position(q)[0]
        velocity[k] = stroke_velocity(leg, q)
        leverage[k] = velocity[k, i_trunk_y]
        for j, (body_1, body_2) in enumerate(leg.transmission_pairs):
            transmission[k, j] = abs(np.sin(q[3 * body_1.index + 2] - q[3 * body_2.index + 2]))
        for j, point in enumerate(leg.joints):
            joints[k, j] = point.position(q) - hip
        n_reached = k + 1

    return StrokeSweep(angles, n_reached, q_all, velocity, trunk_height, foot_x, leverage,
                       transmission, joints)
