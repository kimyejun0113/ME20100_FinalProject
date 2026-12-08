"""Independent reference model of a jumping leg, used only to check the simulator.

The simulator (linkjump) describes a four-bar leg with 12 coordinates and 11
constraint equations and solves for joint forces. This file solves the same
physics the classical way, with ONE coordinate and no constraints:

    s = crank travel in the drive direction

Every body position is written directly as a function of s (closed-form
four-bar geometry), and Lagrange's equation gives

    M(s) s'' + 1/2 M'(s) s'^2 = torque(s') + spring(s) - g * sum(m_i * dy_i/ds)

with M(s) = sum(m_i (x_i'^2 + y_i'^2) + J_i phi_i'^2). Derivatives with
respect to s are taken by central differences. Nothing here imports linkjump,
so agreement between the two is real evidence, not the same code run twice.
"""

from __future__ import annotations

import numpy as np
from scipy.integrate import solve_ivp

STEP = 1e-4  # rad, for finite differences in s


def _rot(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s], [s, c]])


def _circle_intersection(c1, r1, c2, r2, branch):
    d = np.linalg.norm(c2 - c1)
    along = (r1**2 - r2**2 + d**2) / (2 * d)
    height = np.sqrt(r1**2 - along**2)
    unit = (c2 - c1) / d
    return c1 + along * unit + branch * height * np.array([-unit[1], unit[0]])


def _bars(points, density):
    """Mass, centre of mass and inertia of bars joining consecutive points (closed loop if > 2)."""
    points = [np.asarray(p, float) for p in points]
    pairs = [(points[0], points[1])] if len(points) == 2 else \
            [(points[i], points[(i + 1) % len(points)]) for i in range(len(points))]
    masses = np.array([density * np.linalg.norm(b - a) for a, b in pairs])
    centres = np.array([(a + b) / 2 for a, b in pairs])
    lengths = masses / density
    mass = masses.sum()
    com = masses @ centres / mass
    inertia = np.sum(masses * lengths**2 / 12 + masses * np.sum((centres - com) ** 2, axis=1))
    return mass, com, inertia


class ReferenceLeg:
    """`masses`, `inertias` and `poses(s) -> array (n_bodies, 3)` of world (x, y, phi)."""

    def __init__(self, values, trunk_mass=1.0, density=0.1, gravity=9.81,
                 stall_torque=2.0, no_load_speed=20.0):
        self.values = values
        self.gravity = gravity
        self.stall_torque = stall_torque
        self.no_load_speed = no_load_speed
        self.direction = 1 if values["crank_travel"] >= 0 else -1
        self.travel = abs(values["crank_travel"])
        self.stiffness = values.get("spring_stiffness", 0.0)
        self.preload = values.get("spring_preload", 0.0)
        self._setup(trunk_mass, density)

    # -- geometry: single link or four-bar, chosen by the variables present --
    def _setup(self, trunk_mass, density):
        v = self.values
        a = v["crank_length"]
        if "coupler_length" not in v:
            self.masses = np.array([trunk_mass, density * a])
            self.inertias = np.array([0.0, density * a**3 / 12])
            return
        b, c = v["coupler_length"], v["rocker_length"]
        foot = np.array([v["foot_x"], v["foot_y"]])
        coupler_mass, self._coupler_com, coupler_inertia = _bars([(0, 0), (b, 0), foot], density)
        self.masses = np.array([trunk_mass, density * a, coupler_mass, density * c])
        self.inertias = np.array([0.0, density * a**3 / 12, coupler_inertia, density * c**3 / 12])

    def poses(self, s):
        v = self.values
        theta = v["crank_start"] + self.direction * s
        a = v["crank_length"]
        joint_a = a * np.array([np.cos(theta), np.sin(theta)])
        if "coupler_length" not in v:
            foot = joint_a
            relative = [(0.0, 0.0, 0.0), (*(joint_a / 2), theta)]
        else:
            pivot = np.array([v["rocker_pivot_x"], v["rocker_pivot_y"]])
            branch = 1 if v["branch"] >= 0.5 else -1
            joint_b = _circle_intersection(joint_a, v["coupler_length"], pivot, v["rocker_length"], branch)
            phi = np.arctan2(*(joint_b - joint_a)[::-1])
            psi = np.arctan2(*(joint_b - pivot)[::-1])
            foot = joint_a + _rot(phi) @ np.array([v["foot_x"], v["foot_y"]])
            coupler_com = joint_a + _rot(phi) @ self._coupler_com
            relative = [(0.0, 0.0, 0.0), (*(joint_a / 2), theta),
                        (*coupler_com, phi), (*((pivot + joint_b) / 2), psi)]
        poses = np.array(relative, dtype=float)
        poses[:, 1] -= foot[1]  # the foot is on the ground, so the hip is at -foot_y
        return poses

    # -- derivatives with respect to s --------------------------------------
    def _derivatives(self, s):
        minus, centre, plus = self.poses(s - STEP), self.poses(s), self.poses(s + STEP)
        forward, backward = plus - centre, centre - minus
        for delta in (forward, backward):  # angles may wrap around +-pi
            delta[:, 2] = np.angle(np.exp(1j * delta[:, 2]))
        return centre, (forward + backward) / (2 * STEP), (forward - backward) / STEP**2

    def _motor_torque(self, speed):
        return min(max(self.stall_torque * (1 - speed / self.no_load_speed), 0.0), self.stall_torque)

    def state_derivative(self, s, speed):
        """Returns (acceleration, ground force, vertical centre-of-mass velocity)."""
        m, inertia = self.masses, self.inertias
        _, d1, d2 = self._derivatives(s)
        effective_mass = np.sum(m * (d1[:, 0] ** 2 + d1[:, 1] ** 2) + inertia * d1[:, 2] ** 2)
        mass_slope = 2 * np.sum(m * (d1[:, 0] * d2[:, 0] + d1[:, 1] * d2[:, 1])
                                + inertia * d1[:, 2] * d2[:, 2])
        gravity_force = -self.gravity * np.sum(m * d1[:, 1])
        spring_force = self.stiffness * (self.preload - s)
        acceleration = (self._motor_torque(speed) + spring_force + gravity_force
                        - 0.5 * mass_slope * speed**2) / effective_mass
        ground_force = np.sum(m * (self.gravity + d1[:, 1] * acceleration + d2[:, 1] * speed**2))
        com_velocity = np.sum(m * d1[:, 1]) * speed / m.sum()
        return acceleration, ground_force, com_velocity

    def com_height(self, s):
        return np.sum(self.masses * self.poses(s)[:, 1]) / self.masses.sum()

    # -- simulation ----------------------------------------------------------
    def simulate(self, t_max=1.0):
        def rhs(t, y):
            return [y[1], self.state_derivative(y[0], y[1])[0]]

        def liftoff(t, y):
            return self.state_derivative(y[0], y[1])[1]

        def stroke_end(t, y):
            return y[0] - self.travel

        liftoff.terminal, liftoff.direction = True, -1
        stroke_end.terminal, stroke_end.direction = True, 1

        # The finite differences put noise of about 1e-8 into the right-hand
        # side. Asking the integrator for more accuracy than that makes it
        # take thousands of tiny steps without gaining anything.
        solution = solve_ivp(rhs, (0.0, t_max), [0.0, 0.0], method="DOP853",
                             events=(liftoff, stroke_end), rtol=1e-8, atol=1e-10, dense_output=True)
        s_end, speed_end = solution.y[:, -1]
        _, _, com_velocity = self.state_derivative(s_end, speed_end)
        stance_rise = self.com_height(s_end) - self.com_height(0.0)
        reason = "liftoff" if solution.t_events[0].size else "stroke_end"
        return {
            "stance_time": solution.t[-1],
            "end_reason": reason,
            "takeoff_velocity": com_velocity,
            "stance_rise": stance_rise,
            "height": stance_rise + max(com_velocity, 0.0) ** 2 / (2 * self.gravity),
            "initial_ground_force": self.state_derivative(0.0, 0.0)[1],
            "travel_of_time": lambda t: solution.sol(t)[0],
        }
