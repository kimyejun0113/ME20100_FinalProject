"""Integration tests: pendulums against analytical results and energy conservation."""

import numpy as np
import pytest
from scipy.special import ellipk

from linkjump import accelerations, simulate
from tests.builders import DENSITY, build_double_pendulum, build_pendulum

G = 9.81
LENGTH = 0.8


def swing_through_bottom(t, q, v):
    """Zero when the bar (index 0) points straight down, moving counter-clockwise."""
    return q[2] + np.pi / 2


swing_through_bottom.direction = 1


def measured_period(angle):
    model, q0 = build_pendulum(LENGTH, angle)
    exact = exact_period(angle)
    trajectory = simulate(model, q0, np.zeros(3), 2.5 * exact, events=(swing_through_bottom,))
    crossings = trajectory.t_events[0]
    return crossings[1] - crossings[0]


def exact_period(angle):
    """Physical pendulum (uniform bar about its end), any amplitude."""
    small_angle_period = 2 * np.pi * np.sqrt(2 * LENGTH / (3 * G))
    return small_angle_period * (2 / np.pi) * ellipk(np.sin(angle / 2) ** 2)


@pytest.mark.parametrize("angle_deg", [1.0, 30.0, 90.0, 170.0])
def test_period_matches_analytical_solution(angle_deg):
    angle = np.radians(angle_deg)
    assert measured_period(angle) == pytest.approx(exact_period(angle), rel=1e-7)


def test_reaction_force_of_hanging_bar_equals_weight():
    model, q0 = build_pendulum(LENGTH, 0.0)
    a, lam = accelerations(model, q0, np.zeros(3))
    assert np.allclose(a, 0.0, atol=1e-12)
    # The joint is written as (ground point) - (body point) = 0, so the force
    # on the body is +lam; it must cancel the weight.
    assert np.allclose(lam, [0.0, DENSITY * LENGTH * G])


def test_pendulum_conserves_energy_and_keeps_joint_closed():
    model, q0 = build_pendulum(LENGTH, np.radians(120.0))
    trajectory = simulate(model, q0, np.zeros(3), 5.0)
    energy = trajectory.energy(model)
    scale = DENSITY * LENGTH * G * LENGTH
    assert np.max(np.abs(energy - energy[0])) / scale < 1e-8
    assert np.max(trajectory.constraint_error(model)) < 1e-9


def test_double_pendulum_conserves_energy_and_keeps_joints_closed():
    model, q0 = build_double_pendulum(0.5, 0.4, np.radians(100.0), np.radians(160.0))
    assert model.degrees_of_freedom(q0) == 2
    trajectory = simulate(model, q0, np.zeros(6), 5.0)
    energy = trajectory.energy(model)
    scale = DENSITY * 0.9 * G * 0.9
    assert np.max(np.abs(energy - energy[0])) / scale < 1e-8
    assert np.max(trajectory.constraint_error(model)) < 1e-9


def test_inconsistent_initial_state_is_rejected():
    model, q0 = build_pendulum(LENGTH, 0.3)
    q0[0] += 0.01  # pull the bar off its pin
    with pytest.raises(ValueError):
        simulate(model, q0, np.zeros(3), 1.0)
