"""Bodies, body-fixed points, and the Model container of a planar rigid-body system.

Coordinates
-----------
Every body i has three generalized coordinates (x_i, y_i, theta_i): the world
position of its centre of mass and its rotation angle. The coordinate vector
of the whole system is

    q = [x_0, y_0, theta_0, x_1, y_1, theta_1, ...]

Joints do not remove coordinates. They add constraint equations Phi(q) = 0
instead ("maximal coordinates"). This is what lets one piece of code handle
any mechanism: a new mechanism is a new list of bodies and joints, not a new
hand-derived equation of motion.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


def rotation(theta: float) -> np.ndarray:
    """2x2 rotation matrix that maps body-frame vectors to the world frame."""
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s], [s, c]])


def perp(vector: np.ndarray) -> np.ndarray:
    """Rotate a 2D vector by +90 degrees."""
    return np.array([-vector[1], vector[0]])


@dataclass(eq=False)
class Body:
    """A rigid body. `inertia` is the moment of inertia about the centre of mass."""

    name: str
    mass: float
    inertia: float
    index: int = -1  # position in the model, set by Model.add_body

    def __post_init__(self) -> None:
        if self.mass <= 0 or self.inertia <= 0:
            raise ValueError(f"body '{self.name}': mass and inertia must be positive")

    @classmethod
    def bar(cls, name: str, length: float, density: float) -> "Body":
        """Uniform slender bar. Its local x axis runs along the bar, so the two
        ends are at local (-length/2, 0) and (+length/2, 0)."""
        mass = density * length
        return cls(name, mass, mass * length**2 / 12.0)


class Point:
    """A point fixed to a body (given in body coordinates), or fixed to the
    ground when `body` is None (given in world coordinates)."""

    def __init__(self, body: Body | None, local: tuple[float, float]) -> None:
        self.body = body
        self.local = np.asarray(local, dtype=float)

    def position(self, q: np.ndarray) -> np.ndarray:
        if self.body is None:
            return self.local
        i = 3 * self.body.index
        return q[i : i + 2] + rotation(q[i + 2]) @ self.local

    def jacobian(self, q: np.ndarray) -> np.ndarray:
        """2 x n matrix J such that the point velocity is J @ v."""
        jac = np.zeros((2, q.size))
        if self.body is not None:
            i = 3 * self.body.index
            jac[0, i] = 1.0
            jac[1, i + 1] = 1.0
            jac[:, i + 2] = perp(rotation(q[i + 2]) @ self.local)
        return jac

    def velocity(self, q: np.ndarray, v: np.ndarray) -> np.ndarray:
        return self.jacobian(q) @ v

    def centripetal(self, q: np.ndarray, v: np.ndarray) -> np.ndarray:
        """The part of the point acceleration that does not depend on the
        coordinate accelerations: -R(theta) * local * theta_dot**2."""
        if self.body is None:
            return np.zeros(2)
        i = 3 * self.body.index
        return -(rotation(q[i + 2]) @ self.local) * v[i + 2] ** 2


class Model:
    """Container that owns the bodies, constraints and force elements, and
    assembles the system-level vectors and matrices from them."""

    def __init__(self) -> None:
        self.bodies: list[Body] = []
        self.constraints: list = []
        self.forces: list = []
        # Set to False to force the object-by-object reference implementation
        # of the constraint equations (used to test and to time the fast path).
        self.use_compiled = True
        self._compiled = None
        self._compiled_for: tuple | None = None
        self._mass_vector = None

    # ---- building -------------------------------------------------------
    def add_body(self, body: Body) -> Body:
        if any(existing.name == body.name for existing in self.bodies):
            raise ValueError(f"duplicate body name '{body.name}'")
        body.index = len(self.bodies)
        self.bodies.append(body)
        return body

    def add_constraint(self, constraint):
        self.constraints.append(constraint)
        return constraint

    def add_force(self, force):
        self.forces.append(force)
        return force

    def coordinates(self, placements: dict[str, tuple[float, float, float]]) -> np.ndarray:
        """Build q from {body name: (x, y, theta)}."""
        missing = {body.name for body in self.bodies} - set(placements)
        if missing:
            raise KeyError(f"no placement given for bodies: {sorted(missing)}")
        return np.concatenate([placements[body.name] for body in self.bodies]).astype(float)

    # ---- sizes ----------------------------------------------------------
    @property
    def n_coords(self) -> int:
        return 3 * len(self.bodies)

    @property
    def n_constraints(self) -> int:
        return sum(constraint.n_eq for constraint in self.constraints)

    def constraint_rows(self, constraint) -> slice:
        """Rows of the residual / multiplier vector that belong to `constraint`."""
        start = 0
        for candidate in self.constraints:
            if candidate is constraint:
                return slice(start, start + candidate.n_eq)
            start += candidate.n_eq
        raise ValueError("constraint is not part of this model")

    def degrees_of_freedom(self, q: np.ndarray) -> int:
        """Coordinates minus independent constraints at configuration q."""
        if not self.constraints:
            return self.n_coords
        return self.n_coords - np.linalg.matrix_rank(self.jacobian(q))

    # ---- assembled quantities -------------------------------------------
    def mass_vector(self) -> np.ndarray:
        """Diagonal of the mass matrix: [m_0, m_0, J_0, m_1, m_1, J_1, ...].
        It is constant because the coordinates are centre-of-mass coordinates."""
        if self._mass_vector is None or self._mass_vector.size != self.n_coords:
            self._mass_vector = np.concatenate([[b.mass, b.mass, b.inertia] for b in self.bodies])
        return self._mass_vector

    def _fast(self):
        """The vectorized evaluator for the current constraint list, or None
        if it is switched off or a constraint type is not supported by it."""
        state = (self.use_compiled, len(self.bodies), *self.constraints)
        current = self._compiled_for
        if current is None or len(current) != len(state) or any(a is not b for a, b in zip(current, state)):
            from .compiled import CompiledConstraints  # here to avoid a circular import

            usable = self.use_compiled and CompiledConstraints.supports(self.constraints)
            self._compiled = CompiledConstraints(self.constraints, self.n_coords) if usable else None
            self._compiled_for = state
        return self._compiled

    def residual(self, q: np.ndarray, extra: tuple = ()) -> np.ndarray:
        fast = self._fast()
        own = [fast.residual(q)] if fast else [c.residual(q) for c in self.constraints]
        parts = own + [c.residual(q) for c in extra]
        if len(parts) == 1:
            return parts[0]
        return np.concatenate(parts) if parts else np.zeros(0)

    def jacobian(self, q: np.ndarray, extra: tuple = ()) -> np.ndarray:
        fast = self._fast()
        own = [fast.jacobian(q)] if fast else [c.jacobian(q) for c in self.constraints]
        parts = own + [c.jacobian(q) for c in extra]
        if len(parts) == 1:
            return parts[0]
        return np.vstack(parts) if parts else np.zeros((0, q.size))

    def constraint_terms(self, q: np.ndarray, v: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(residual, jacobian, gamma) together; cheaper than three separate calls."""
        fast = self._fast()
        if fast:
            return fast.evaluate(q, v)
        return self.residual(q), self.jacobian(q), self.gamma(q, v)

    def gamma(self, q: np.ndarray, v: np.ndarray) -> np.ndarray:
        """Right-hand side of the acceleration constraint: Phi_q @ a = gamma."""
        fast = self._fast()
        if fast:
            return fast.gamma(q, v)
        parts = [c.gamma(q, v) for c in self.constraints]
        return np.concatenate(parts) if parts else np.zeros(0)

    def applied_force(self, q: np.ndarray, v: np.ndarray, t: float) -> np.ndarray:
        total = np.zeros(self.n_coords)
        for force in self.forces:
            total += force.generalized_force(self, q, v, t)
        return total

    def nonconservative_power(self, q: np.ndarray, v: np.ndarray, t: float) -> float:
        return float(sum(force.power(self, q, v, t) for force in self.forces))

    # ---- centre of mass -------------------------------------------------
    def total_mass(self) -> float:
        return float(sum(body.mass for body in self.bodies))

    def center_of_mass(self, q: np.ndarray) -> np.ndarray:
        masses = self.mass_vector()[0::3]
        return np.array([masses @ q[0::3], masses @ q[1::3]]) / masses.sum()

    def com_velocity(self, v: np.ndarray) -> np.ndarray:
        return self.center_of_mass(v)  # same weighted average, applied to velocities

    # ---- energy ---------------------------------------------------------
    def kinetic_energy(self, v: np.ndarray) -> float:
        return 0.5 * float(np.sum(self.mass_vector() * v**2))

    def potential_energy(self, q: np.ndarray) -> float:
        return float(sum(force.potential_energy(self, q) for force in self.forces))

    def energy(self, q: np.ndarray, v: np.ndarray) -> float:
        return self.kinetic_energy(v) + self.potential_energy(q)
