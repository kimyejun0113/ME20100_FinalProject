"""Kinematic constraints (joints).

Every constraint class provides the same four things, which is the whole
interface the solver relies on:

    n_eq             number of scalar equations
    residual(q)      Phi(q), zero when the constraint is satisfied
    jacobian(q)      d Phi / d q, shape (n_eq, n_coords)
    gamma(q, v)      right-hand side of the acceleration equation
                     Phi_q @ a = gamma, obtained by differentiating
                     Phi(q) = 0 twice in time
"""

from __future__ import annotations

import numpy as np

from .model import Body, Point

_COORDINATE_OFFSET = {"x": 0, "y": 1, "theta": 2}


class RevoluteJoint:
    """Pin joint: two points (on two bodies, or on a body and the ground)
    must coincide."""

    n_eq = 2

    def __init__(self, point_a: Point, point_b: Point) -> None:
        self.point_a = point_a
        self.point_b = point_b

    def residual(self, q: np.ndarray) -> np.ndarray:
        return self.point_a.position(q) - self.point_b.position(q)

    def jacobian(self, q: np.ndarray) -> np.ndarray:
        return self.point_a.jacobian(q) - self.point_b.jacobian(q)

    def gamma(self, q: np.ndarray, v: np.ndarray) -> np.ndarray:
        return -(self.point_a.centripetal(q, v) - self.point_b.centripetal(q, v))


class GroundContact:
    """A point (the foot) stays at ground height. Horizontal sliding is free,
    i.e. the ground is frictionless.

    The equation itself is two-sided, but real ground can only push. The
    multiplier tells which case we are in: `normal_force(lam)` is the upward
    force of the ground on the foot, and the jump simulation removes the
    contact at the instant this force reaches zero (take-off).
    """

    n_eq = 1

    def __init__(self, point: Point, height: float = 0.0) -> None:
        self.point = point
        self.height = height

    def residual(self, q: np.ndarray) -> np.ndarray:
        return np.array([self.point.position(q)[1] - self.height])

    def jacobian(self, q: np.ndarray) -> np.ndarray:
        return self.point.jacobian(q)[1:2]

    def gamma(self, q: np.ndarray, v: np.ndarray) -> np.ndarray:
        return np.array([-self.point.centripetal(q, v)[1]])

    @staticmethod
    def normal_force(lam: float) -> float:
        # Equations of motion are M a + Phi_q^T lam = Q, so the constraint
        # pushes the system with -Phi_q^T lam: an upward force of -lam.
        return -lam


class CoordinateLock:
    """Hold one coordinate of one body at a fixed value.

    Used for a vertical rail (lock x and theta of the body) and as a temporary
    "driver" during assembly (set the crank angle, then solve for the rest).
    """

    n_eq = 1

    def __init__(self, body: Body, coordinate: str, value: float) -> None:
        if coordinate not in _COORDINATE_OFFSET:
            raise ValueError("coordinate must be 'x', 'y' or 'theta'")
        self.body = body
        self.offset = _COORDINATE_OFFSET[coordinate]
        self.value = float(value)

    def _index(self) -> int:
        return 3 * self.body.index + self.offset

    def residual(self, q: np.ndarray) -> np.ndarray:
        return np.array([q[self._index()] - self.value])

    def jacobian(self, q: np.ndarray) -> np.ndarray:
        jac = np.zeros((1, q.size))
        jac[0, self._index()] = 1.0
        return jac

    def gamma(self, q: np.ndarray, v: np.ndarray) -> np.ndarray:
        return np.zeros(1)
