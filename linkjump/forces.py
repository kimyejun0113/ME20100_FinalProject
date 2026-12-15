"""Force elements.

Every force class derives from ForceElement and provides:

    generalized_force(model, q, v, t)   vector of length n_coords
    potential_energy(model, q)          scalar, 0.0 for non-conservative forces
    power(model, q, v, t)               rate of work done ON the system by a
                                        non-conservative force, 0.0 otherwise

`power` is what makes an exact energy balance possible: the integrator
accumulates it, and energy(t) - energy(0) must equal that accumulated work.
"""

from __future__ import annotations

from typing import Callable

import numpy as np

from .model import Body, Point


def _theta_index(body: Body | None) -> int | None:
    return None if body is None else 3 * body.index + 2


class ForceElement:
    def generalized_force(self, model, q: np.ndarray, v: np.ndarray, t: float) -> np.ndarray:
        raise NotImplementedError

    def potential_energy(self, model, q: np.ndarray) -> float:
        return 0.0

    def power(self, model, q: np.ndarray, v: np.ndarray, t: float) -> float:
        return 0.0


class Gravity(ForceElement):
    """Uniform gravity in the -y direction."""

    def __init__(self, g: float = 9.81) -> None:
        self.g = g

    def generalized_force(self, model, q, v, t):
        force = np.zeros(model.n_coords)
        force[1::3] = -self.g * model.mass_vector()[1::3]
        return force

    def potential_energy(self, model, q):
        return float(self.g * np.dot(model.mass_vector()[1::3], q[1::3]))


class Motor(ForceElement):
    """DC-motor-like actuator between two bodies with a linear torque-speed curve.

        torque = stall_torque * (1 - omega / no_load_speed),  clipped to [lower, stall_torque]

    `omega` is the speed of `rotor` relative to `stator`, counted positive in
    the drive direction (+1 counter-clockwise, -1 clockwise). The upper clip is
    the current limit when it is driven backwards. Above the no-load speed the
    motor either free-wheels (`brakes=False`, lower = 0, the default) or, like
    a real DC motor whose voltage stays on, brakes as a generator
    (`brakes=True`, lower = -stall_torque, again the current limit).
    `stator=None` mounts the motor on the ground.
    """

    def __init__(self, stator: Body | None, rotor: Body, stall_torque: float,
                 no_load_speed: float, direction: int = 1, brakes: bool = False) -> None:
        if stall_torque <= 0 or no_load_speed <= 0:
            raise ValueError("stall_torque and no_load_speed must be positive")
        if direction not in (1, -1):
            raise ValueError("direction must be +1 or -1")
        self.stator = stator
        self.rotor = rotor
        self.stall_torque = stall_torque
        self.no_load_speed = no_load_speed
        self.direction = direction
        self.brakes = brakes

    def torque(self, omega: float) -> float:
        linear = self.stall_torque * (1.0 - omega / self.no_load_speed)
        lower = -self.stall_torque if self.brakes else 0.0
        return min(max(linear, lower), self.stall_torque)

    def relative_speed(self, v: np.ndarray) -> float:
        i_stator = _theta_index(self.stator)
        stator_speed = 0.0 if i_stator is None else v[i_stator]
        return self.direction * (v[_theta_index(self.rotor)] - stator_speed)

    def generalized_force(self, model, q, v, t):
        signed_torque = self.direction * self.torque(self.relative_speed(v))
        force = np.zeros(model.n_coords)
        force[_theta_index(self.rotor)] += signed_torque
        if self.stator is not None:
            force[_theta_index(self.stator)] -= signed_torque  # reaction on the stator
        return force

    def power(self, model, q, v, t):
        omega = self.relative_speed(v)
        return self.torque(omega) * omega


class TorsionSpring(ForceElement):
    """Linear torsion spring between two bodies (`body_a=None` is the ground).

    Deflection = (theta_b - theta_a) - rest_angle; the spring pulls the
    relative angle back towards `rest_angle`.
    """

    def __init__(self, body_a: Body | None, body_b: Body, stiffness: float, rest_angle: float) -> None:
        if stiffness < 0:
            raise ValueError("stiffness must not be negative")
        self.body_a = body_a
        self.body_b = body_b
        self.stiffness = stiffness
        self.rest_angle = rest_angle

    def deflection(self, q: np.ndarray) -> float:
        i_a = _theta_index(self.body_a)
        angle_a = 0.0 if i_a is None else q[i_a]
        return q[_theta_index(self.body_b)] - angle_a - self.rest_angle

    def generalized_force(self, model, q, v, t):
        torque = -self.stiffness * self.deflection(q)
        force = np.zeros(model.n_coords)
        force[_theta_index(self.body_b)] += torque
        if self.body_a is not None:
            force[_theta_index(self.body_a)] -= torque
        return force

    def potential_energy(self, model, q):
        return 0.5 * self.stiffness * self.deflection(q) ** 2


class PointForce(ForceElement):
    """A prescribed force vector F(t), in world axes, applied at a body point."""

    def __init__(self, point: Point, force_of_time: Callable[[float], np.ndarray]) -> None:
        self.point = point
        self.force_of_time = force_of_time

    def generalized_force(self, model, q, v, t):
        return self.point.jacobian(q).T @ np.asarray(self.force_of_time(t), dtype=float)

    def power(self, model, q, v, t):
        return float(np.dot(self.force_of_time(t), self.point.velocity(q, v)))
