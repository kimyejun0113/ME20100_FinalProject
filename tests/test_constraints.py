"""Unit tests: constraint derivatives against finite differences."""

import numpy as np
import pytest

from linkjump import Body, CoordinateLock, GroundContact, Model, Point, RevoluteJoint


@pytest.fixture
def two_bodies():
    model = Model()
    first = model.add_body(Body("first", 1.0, 0.1))
    second = model.add_body(Body("second", 2.0, 0.3))
    rng = np.random.default_rng(0)
    q = rng.normal(size=6)
    v = rng.normal(size=6)
    return model, first, second, q, v


def finite_difference_jacobian(function, q, step=1e-6):
    columns = []
    for k in range(q.size):
        dq = np.zeros(q.size)
        dq[k] = step
        columns.append((function(q + dq) - function(q - dq)) / (2 * step))
    return np.array(columns).T


def constraints_under_test(first, second):
    return [
        RevoluteJoint(Point(first, (0.3, -0.2)), Point(second, (-0.5, 0.1))),
        RevoluteJoint(Point(None, (1.0, 2.0)), Point(second, (0.4, 0.7))),
        CoordinateLock(first, "theta", 0.25),
        GroundContact(Point(second, (0.2, -0.6))),
    ]


def test_point_on_ground_does_not_move(two_bodies):
    _, _, _, q, v = two_bodies
    point = Point(None, (1.0, 2.0))
    assert np.allclose(point.position(q), [1.0, 2.0])
    assert np.allclose(point.velocity(q, v), 0.0)


def test_point_position_for_quarter_turn():
    model = Model()
    body = model.add_body(Body("body", 1.0, 1.0))
    q = np.array([1.0, 2.0, np.pi / 2])
    assert np.allclose(Point(body, (1.0, 0.0)).position(q), [1.0, 3.0])


def test_jacobian_matches_finite_difference(two_bodies):
    _, first, second, q, _ = two_bodies
    for constraint in constraints_under_test(first, second):
        numeric = finite_difference_jacobian(constraint.residual, q)
        assert np.allclose(constraint.jacobian(q), numeric, atol=1e-8)


def test_gamma_matches_finite_difference(two_bodies):
    """With zero acceleration, d/dt (Phi_q v) must equal -gamma."""
    _, first, second, q, v = two_bodies
    step = 1e-6
    for constraint in constraints_under_test(first, second):
        ahead = constraint.jacobian(q + step * v) @ v
        behind = constraint.jacobian(q - step * v) @ v
        assert np.allclose((ahead - behind) / (2 * step), -constraint.gamma(q, v), atol=1e-7)


def test_invalid_inputs_are_rejected(two_bodies):
    model, first, _, _, _ = two_bodies
    with pytest.raises(ValueError):
        Body("massless", 0.0, 1.0)
    with pytest.raises(ValueError):
        CoordinateLock(first, "z", 0.0)
    with pytest.raises(ValueError):
        model.add_body(Body("first", 1.0, 1.0))
