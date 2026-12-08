"""Benchmark mechanisms with known answers, shared by the tests."""

from __future__ import annotations

import numpy as np

from linkjump import Body, Gravity, Model, Point, RevoluteJoint

DENSITY = 1.0  # kg/m, uniform bars


def bar_placement(start: np.ndarray, end: np.ndarray) -> tuple[float, float, float]:
    """(x, y, theta) of a bar whose two ends are at `start` and `end`."""
    centre = 0.5 * (np.asarray(start) + np.asarray(end))
    direction = np.asarray(end) - np.asarray(start)
    return centre[0], centre[1], np.arctan2(direction[1], direction[0])


def build_pendulum(length: float, angle_from_vertical: float):
    """Uniform bar hanging from a ground pin at the origin."""
    model = Model()
    bar = model.add_body(Body.bar("bar", length, DENSITY))
    model.add_constraint(RevoluteJoint(Point(None, (0.0, 0.0)), Point(bar, (-length / 2, 0.0))))
    model.add_force(Gravity())
    tip = length * np.array([np.sin(angle_from_vertical), -np.cos(angle_from_vertical)])
    q0 = model.coordinates({"bar": bar_placement((0.0, 0.0), tip)})
    return model, q0


def build_double_pendulum(length_1: float, length_2: float, angle_1: float, angle_2: float):
    """Two bars in a chain; angles are measured from the downward vertical."""
    model = Model()
    upper = model.add_body(Body.bar("upper", length_1, DENSITY))
    lower = model.add_body(Body.bar("lower", length_2, DENSITY))
    model.add_constraint(RevoluteJoint(Point(None, (0.0, 0.0)), Point(upper, (-length_1 / 2, 0.0))))
    model.add_constraint(RevoluteJoint(Point(upper, (length_1 / 2, 0.0)), Point(lower, (-length_2 / 2, 0.0))))
    model.add_force(Gravity())
    elbow = length_1 * np.array([np.sin(angle_1), -np.cos(angle_1)])
    tip = elbow + length_2 * np.array([np.sin(angle_2), -np.cos(angle_2)])
    q0 = model.coordinates({
        "upper": bar_placement((0.0, 0.0), elbow),
        "lower": bar_placement(elbow, tip),
    })
    return model, q0


def fourbar_closed_form(a: float, b: float, c: float, d: float, crank_angle: float, branch: int = 1):
    """Joint positions A (crank-coupler) and B (coupler-rocker) of a four-bar
    with ground pivots at (0, 0) and (d, 0), from the intersection of two
    circles. Independent of the simulator; used as the reference answer."""
    point_a = a * np.array([np.cos(crank_angle), np.sin(crank_angle)])
    to_o4 = np.array([d, 0.0]) - point_a
    distance = np.linalg.norm(to_o4)
    along = (b**2 - c**2 + distance**2) / (2.0 * distance)
    height_squared = b**2 - along**2
    if height_squared < 0.0:
        raise ValueError("four-bar cannot be assembled at this crank angle")
    unit = to_o4 / distance
    normal = np.array([-unit[1], unit[0]])
    point_b = point_a + along * unit + branch * np.sqrt(height_squared) * normal
    return point_a, point_b


def build_fourbar(a: float, b: float, c: float, d: float):
    """Four-bar: crank a, coupler b, rocker c, ground d. Returns (model, bodies)."""
    model = Model()
    crank = model.add_body(Body.bar("crank", a, DENSITY))
    coupler = model.add_body(Body.bar("coupler", b, DENSITY))
    rocker = model.add_body(Body.bar("rocker", c, DENSITY))
    model.add_constraint(RevoluteJoint(Point(None, (0.0, 0.0)), Point(crank, (-a / 2, 0.0))))
    model.add_constraint(RevoluteJoint(Point(crank, (a / 2, 0.0)), Point(coupler, (-b / 2, 0.0))))
    model.add_constraint(RevoluteJoint(Point(coupler, (b / 2, 0.0)), Point(rocker, (c / 2, 0.0))))
    model.add_constraint(RevoluteJoint(Point(rocker, (-c / 2, 0.0)), Point(None, (d, 0.0))))
    model.add_force(Gravity())
    return model, (crank, coupler, rocker)


def fourbar_coordinates(model, d: float, point_a: np.ndarray, point_b: np.ndarray) -> np.ndarray:
    return model.coordinates({
        "crank": bar_placement((0.0, 0.0), point_a),
        "coupler": bar_placement(point_a, point_b),
        "rocker": bar_placement((d, 0.0), point_b),
    })
