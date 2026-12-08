"""Vectorized evaluation of all constraints of a model in one pass.

Why this exists
---------------
The constraint classes in constraints.py are written for clarity: each joint
asks each of its points for a position, a Jacobian and an acceleration term,
and each of those rebuilds a rotation matrix. Profiling a jump simulation
showed that about 70 % of the run time went into exactly that (see
scripts/profile_evaluation.py). The result is the same if all points of all
joints are rotated together with array operations, which is what this class
does. The object-by-object code is kept as the reference implementation, and
tests/test_compiled.py checks that both give identical numbers.

How it works
------------
Every supported constraint row is a signed sum of point coordinates:

    revolute joint   rows (x, y):  + point_a  - point_b
    ground contact   row  (y):     + point
    coordinate lock  row:          + one coordinate - value

So the whole constraint set is described by a list of "terms"
(row, axis, sign, body, local point). For a term on body b with local point
s, the rotated vector u = R(theta_b) s gives everything that is needed:

    residual   += sign * (r_b + u)[axis]
    d/d r_b     = sign                         (constant, stored once)
    d/d theta_b = sign * perp(u)[axis]
    gamma      += sign * u[axis] * theta_dot_b**2
"""

from __future__ import annotations

import numpy as np

from .constraints import CoordinateLock, GroundContact, RevoluteJoint


class CompiledConstraints:
    SUPPORTED = (RevoluteJoint, GroundContact, CoordinateLock)

    @classmethod
    def supports(cls, constraints) -> bool:
        return all(type(c) in cls.SUPPORTED for c in constraints)

    def __init__(self, constraints, n_coords: int) -> None:
        self.n_rows = sum(c.n_eq for c in constraints)
        self.n_coords = n_coords
        constant = np.zeros(self.n_rows)               # residual part independent of q
        base_jacobian = np.zeros((self.n_rows, n_coords))
        rows, axes, signs, bodies, locals_ = [], [], [], [], []

        def add_point(row: int, axis: int, sign: float, point) -> None:
            if point.body is None:                      # ground point: a constant
                constant[row] += sign * point.local[axis]
                return
            rows.append(row), axes.append(axis), signs.append(sign)
            bodies.append(point.body.index), locals_.append(point.local)
            base_jacobian[row, 3 * point.body.index + axis] += sign

        row = 0
        for constraint in constraints:
            if isinstance(constraint, RevoluteJoint):
                for axis in (0, 1):
                    add_point(row + axis, axis, +1.0, constraint.point_a)
                    add_point(row + axis, axis, -1.0, constraint.point_b)
            elif isinstance(constraint, GroundContact):
                add_point(row, 1, +1.0, constraint.point)
                constant[row] -= constraint.height
            else:  # CoordinateLock
                index = 3 * constraint.body.index + constraint.offset
                base_jacobian[row, index] += 1.0
                constant[row] -= constraint.value
            row += constraint.n_eq

        self._constant = constant
        self._base_jacobian = base_jacobian
        self._linear = base_jacobian.copy()             # residual part linear in q (see below)
        self._rows = np.array(rows, dtype=int)
        self._signs = np.array(signs, dtype=float)
        self._is_y = np.array(axes, dtype=bool)
        bodies = np.array(bodies, dtype=int)
        self._theta = 3 * bodies + 2
        local = np.array(locals_, dtype=float).reshape(-1, 2)
        self._local_x, self._local_y = local[:, 0], local[:, 1]
        # Flat positions of the d/d theta entries inside the Jacobian.
        self._flat = self._rows * n_coords + self._theta

    def _rotated(self, q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """u = R(theta) s for every term, as (component along the term's own
        axis, component along perp(u) for that axis)."""
        angle = q[self._theta]
        cos, sin = np.cos(angle), np.sin(angle)
        u_x = cos * self._local_x - sin * self._local_y
        u_y = sin * self._local_x + cos * self._local_y
        along = np.where(self._is_y, u_y, u_x)
        perpendicular = np.where(self._is_y, u_x, -u_y)   # perp(u) = (-u_y, u_x)
        return along, perpendicular

    def evaluate(self, q: np.ndarray, v: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(residual, jacobian, gamma) with the rotations computed only once.
        This is what the equations of motion call at every time step."""
        along, perpendicular = self._rotated(q)
        signed = self._signs * along
        residual = self._constant + self._linear @ q + np.bincount(
            self._rows, weights=signed, minlength=self.n_rows)
        jac = self._base_jacobian.copy()
        np.add.at(jac.reshape(-1), self._flat, self._signs * perpendicular)
        gamma = np.bincount(self._rows, weights=signed * v[self._theta] ** 2, minlength=self.n_rows)
        return residual, jac, gamma

    def residual(self, q: np.ndarray) -> np.ndarray:
        along, _ = self._rotated(q)
        rotated_part = np.bincount(self._rows, weights=self._signs * along, minlength=self.n_rows)
        # The translation part sign * r_b[axis] and the lock part are linear
        # in q with exactly the constant Jacobian entries as coefficients.
        return self._constant + self._linear @ q + rotated_part

    def jacobian(self, q: np.ndarray) -> np.ndarray:
        _, perpendicular = self._rotated(q)
        jac = self._base_jacobian.copy()
        np.add.at(jac.reshape(-1), self._flat, self._signs * perpendicular)
        return jac

    def gamma(self, q: np.ndarray, v: np.ndarray) -> np.ndarray:
        along, _ = self._rotated(q)
        weights = self._signs * along * v[self._theta] ** 2
        return np.bincount(self._rows, weights=weights, minlength=self.n_rows)
