"""Point-mass yardsticks for the leg designs. Independent of the simulator.

A leg is a transmission: it turns crank angle into body height. Its local
ratio, the *leverage* r = dy/d(theta) in m/rad, decides how the motor's torque
and speed become force and velocity at the body:

    force F = torque / r            velocity v = motor speed * r

Small r: large force, but the motor must spin fast to move the body.
Large r: the body moves quickly per radian, but the force is small.

The yardsticks below treat the whole robot as one point mass m moving
vertically, with a massless leg and the motor's linear torque-speed curve
tau(w) = Ts (1 - w / w0). They answer "how high could ANY leg jump with this
motor?", which tells how good a simulated design is.

1. Power limit (any transmission, any stroke).
   The motor power tau * w is at most P = Ts w0 / 4, reached at w = w0 / 2.
   While pushing, m v dv/dt = F v - m g v <= P - m g v, so the body speed
   stays below

        v_limit = P / (m g)        and the jump below v_limit^2 / (2 g).

2. Ideal transmission for a stroke s.
   At body speed v, the largest force any ratio can give is P / v (choose
   r = 2 v / w0, which keeps the motor at w0 / 2). Pushing with the largest
   possible force at every instant gives the largest speed at every height
   (dv/dy = (F - m g) / (m v) is largest for the largest F), so the best
   take-off speed after a stroke s follows from

        m v dv/dy = P / v - m g,   v(0) = 0,

   which integrates in closed form (a = P / m):

        y(v) = -v^2 / (2 g) - a v / g^2 - (a^2 / g^3) ln(1 - g v / a).

   The leverage this needs at height y is r*(y) = 2 v*(y) / w0: it starts at
   zero (infinite force at standstill) and grows as the body speeds up.

3. Constant ratio (a gear and rack, a cable drum: what a linkage must beat).
   y = r theta with fixed r:

        m dv/dt = (Ts / r) (1 - v / (r w0)) - m g,

   integrated until y = s, with the best r for that stroke.

Neglected in all three: link mass and inertia (part of the motor work goes
into moving the links) and any size or shape limit on the leg.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.integrate import solve_ivp
from scipy.optimize import brentq, minimize_scalar


def jump_height(takeoff_speed: float, gravity: float = 9.81) -> float:
    """Rise of a point mass after take-off (ballistic flight)."""
    return max(takeoff_speed, 0.0) ** 2 / (2.0 * gravity)


@dataclass(frozen=True)
class PointMassRobot:
    mass: float               # kg, whole robot
    stall_torque: float       # N m
    no_load_speed: float      # rad/s
    gravity: float = 9.81     # m/s^2

    @classmethod
    def from_parameters(cls, params, mass: float) -> "PointMassRobot":
        """Same motor and gravity as a `LegParameters`, with a given total mass."""
        return cls(mass, params.stall_torque, params.no_load_speed, params.gravity)

    # ---- 1. power limit ------------------------------------------------------
    @property
    def peak_power(self) -> float:
        return self.stall_torque * self.no_load_speed / 4.0

    @property
    def power_limited_speed(self) -> float:
        return self.peak_power / (self.mass * self.gravity)

    @property
    def power_limited_height(self) -> float:
        return jump_height(self.power_limited_speed, self.gravity)

    # ---- 2. ideal transmission -------------------------------------------------
    def ideal_stroke(self, speed):
        """Stroke the ideal transmission needs to reach `speed` (closed form)."""
        v = np.asarray(speed, dtype=float)
        a, g = self.peak_power / self.mass, self.gravity
        if np.any(v < 0.0) or np.any(v >= a / g):
            raise ValueError("speed must be in [0, power-limited speed)")
        return -v**2 / (2 * g) - a * v / g**2 - (a**2 / g**3) * np.log1p(-g * v / a)

    def ideal_takeoff_speed(self, stroke: float) -> float:
        """Best possible take-off speed after pushing over `stroke` metres."""
        if stroke <= 0.0:
            return 0.0
        v_top = self.power_limited_speed * (1 - 1e-15)
        if self.ideal_stroke(v_top) <= stroke:
            return v_top    # strokes of metres: the speed is at the power limit to 1e-15
        return brentq(lambda v: self.ideal_stroke(v) - stroke, 0.0, v_top, xtol=1e-14, rtol=1e-13)

    def ideal_height(self, stroke: float) -> float:
        return jump_height(self.ideal_takeoff_speed(stroke), self.gravity)

    def ideal_leverage(self, height) -> np.ndarray:
        """Leverage r*(y) = 2 v*(y) / w0 of the ideal transmission at a height
        `height` above the crouch."""
        heights = np.atleast_1d(np.asarray(height, dtype=float))
        speeds = np.array([self.ideal_takeoff_speed(y) for y in heights])
        return 2.0 * speeds / self.no_load_speed

    # ---- 3. constant ratio -------------------------------------------------------
    def constant_ratio_takeoff_speed(self, stroke: float, ratio: float) -> float:
        """Take-off speed with a constant leverage `ratio` (m/rad) over `stroke`.

        From rest the speed rises towards ratio * w0 * (1 - m g ratio / Ts),
        always below the no-load speed of the motor, so the motor torque stays
        positive and the body leaves only at the end of the stroke."""
        m, g, ts, w0 = self.mass, self.gravity, self.stall_torque, self.no_load_speed
        if stroke <= 0.0 or ts / ratio <= m * g:
            return 0.0   # cannot even lift its own weight

        def rhs(_, state):
            torque = np.clip(ts * (1.0 - state[1] / (ratio * w0)), 0.0, ts)
            return [state[1], torque / ratio / m - g]

        def stroke_end(_, state):
            return state[0] - stroke
        stroke_end.terminal = True

        solution = solve_ivp(rhs, (0.0, 100.0), [0.0, 0.0], method="DOP853", events=stroke_end,
                             rtol=1e-11, atol=1e-13)
        if solution.t_events[0].size == 0:
            raise RuntimeError("stroke not completed")
        return float(solution.y_events[0][0][1])

    def best_constant_ratio(self, stroke: float) -> tuple[float, float]:
        """(ratio, take-off speed) of the best constant ratio for `stroke`."""
        upper = self.stall_torque / (self.mass * self.gravity)   # larger ratios cannot lift the robot
        result = minimize_scalar(lambda r: -self.constant_ratio_takeoff_speed(stroke, r),
                                 bounds=(1e-4, upper), method="bounded",
                                 options={"xatol": 1e-9})
        return float(result.x), float(-result.fun)

    def constant_ratio_height(self, stroke: float) -> float:
        return jump_height(self.best_constant_ratio(stroke)[1], self.gravity)
