"""Four-bar linkage: assembly against the closed-form solution, and dynamics."""

import numpy as np
import pytest

from linkjump import AssemblyError, CoordinateLock, Point, assemble, consistent_velocity, simulate
from tests.builders import build_fourbar, fourbar_closed_form, fourbar_coordinates

# Grashof crank-rocker (shortest + longest <= sum of the other two): the crank
# can make a full turn.
A, B, C, D = 1.0, 3.0, 3.0, 3.5


def test_fourbar_has_one_degree_of_freedom():
    model, _ = build_fourbar(A, B, C, D)
    q = fourbar_coordinates(model, D, *fourbar_closed_form(A, B, C, D, 1.0))
    assert model.n_coords == 9 and model.n_constraints == 8
    assert model.degrees_of_freedom(q) == 1


def test_assembly_follows_closed_form_over_a_full_crank_turn():
    model, (crank, coupler, _) = build_fourbar(A, B, C, D)
    joint_b = Point(coupler, (B / 2, 0.0))
    q = fourbar_coordinates(model, D, *fourbar_closed_form(A, B, C, D, 0.0))
    for crank_angle in np.linspace(0.0, 2 * np.pi, 73):
        # Previous solution is the guess, so the mechanism stays on its branch.
        q = assemble(model, q, extra=(CoordinateLock(crank, "theta", crank_angle),))
        _, expected_b = fourbar_closed_form(A, B, C, D, crank_angle)
        assert np.allclose(joint_b.position(q), expected_b, atol=1e-10)


def test_assembly_recovers_from_a_rough_sketch():
    model, (crank, _, _) = build_fourbar(A, B, C, D)
    exact = fourbar_coordinates(model, D, *fourbar_closed_form(A, B, C, D, 1.0))
    sketch = exact + np.random.default_rng(1).normal(scale=0.05, size=exact.size)
    q = assemble(model, sketch, extra=(CoordinateLock(crank, "theta", 1.0),))
    assert np.allclose(q, exact, atol=1e-10)


def test_parallelogram_keeps_rocker_parallel_to_crank():
    model, (crank, _, rocker) = build_fourbar(1.0, 2.0, 1.0, 2.0)
    q = fourbar_coordinates(model, 2.0, *fourbar_closed_form(1.0, 2.0, 1.0, 2.0, 0.5))
    for crank_angle in np.linspace(0.5, 2.5, 21):
        q = assemble(model, q, extra=(CoordinateLock(crank, "theta", crank_angle),))
        assert q[3 * rocker.index + 2] == pytest.approx(crank_angle, abs=1e-10)


def test_links_too_short_to_reach_raise_assembly_error():
    model, _ = build_fourbar(1.0, 1.0, 1.0, 5.0)
    sketch = fourbar_coordinates(model, 5.0, np.array([0.0, 1.0]), np.array([5.0, 1.0]))
    with pytest.raises(AssemblyError):
        assemble(model, sketch)


def test_consistent_velocity_satisfies_velocity_constraints():
    model, (crank, _, _) = build_fourbar(A, B, C, D)
    q = fourbar_coordinates(model, D, *fourbar_closed_form(A, B, C, D, 1.0))
    v_guess = np.zeros(9)
    v_guess[3 * crank.index + 2] = 2.0
    v = consistent_velocity(model, q, v_guess)
    assert np.max(np.abs(model.jacobian(q) @ v)) < 1e-12
    assert np.linalg.norm(v) > 0.1  # the mechanism is actually moving


def test_fourbar_falling_under_gravity_conserves_energy():
    model, _ = build_fourbar(A, B, C, D)
    q0 = fourbar_coordinates(model, D, *fourbar_closed_form(A, B, C, D, np.radians(60.0)))
    trajectory = simulate(model, q0, np.zeros(9), 5.0)
    energy = trajectory.energy(model)
    scale = (A + B + C) * 9.81 * B
    assert np.max(np.abs(energy - energy[0])) / scale < 1e-8
    assert np.max(trajectory.constraint_error(model)) < 1e-9
    assert np.ptp(trajectory.q[:, 2]) > 0.5  # the crank really moved
