"""Links: rigid bodies described the way a designer draws them.

A link is drawn in its own "design frame" as a set of named points (its joint
locations and, possibly, the foot) joined by straight bars. The simulator
needs something different: a mass, an inertia, and every point measured from
the centre of mass. `make_link` does that conversion.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .model import Body, Point, rotation


@dataclass
class Link:
    body: Body
    points: dict[str, Point]
    com: np.ndarray                    # centre of mass, in the design frame
    design_points: dict[str, np.ndarray]
    segments: list[tuple[str, str]]    # bars, kept for drawing

    def placement(self, origin, angle: float) -> tuple[float, float, float]:
        """Body coordinates (x, y, theta) that put the design-frame origin at
        `origin` with the design x axis rotated by `angle`."""
        centre = np.asarray(origin, dtype=float) + rotation(angle) @ self.com
        return centre[0], centre[1], angle


def make_link(name: str, points: dict[str, tuple[float, float]],
              segments: list[tuple[str, str]], density: float) -> Link:
    """Link made of uniform bars (`density` in kg/m) between the named points."""
    design_points = {key: np.asarray(value, dtype=float) for key, value in points.items()}
    masses, centres, lengths = [], [], []
    for start, end in segments:
        length = np.linalg.norm(design_points[end] - design_points[start])
        if length > 0.0:
            masses.append(density * length)
            centres.append(0.5 * (design_points[start] + design_points[end]))
            lengths.append(length)
    if not masses:
        raise ValueError(f"link '{name}' has no bar of non-zero length")

    masses, centres, lengths = np.array(masses), np.array(centres), np.array(lengths)
    mass = masses.sum()
    com = masses @ centres / mass
    # Each bar: inertia about its own centre, moved to the link's centre of
    # mass with the parallel-axis theorem.
    inertia = np.sum(masses * lengths**2 / 12.0 + masses * np.sum((centres - com) ** 2, axis=1))
    return _finish_link(Body(name, mass, inertia), design_points, com, segments)


def make_block(name: str, mass: float, inertia: float,
               points: dict[str, tuple[float, float]]) -> Link:
    """Lumped body (the trunk) with its centre of mass at the design origin."""
    design_points = {key: np.asarray(value, dtype=float) for key, value in points.items()}
    return _finish_link(Body(name, mass, inertia), design_points, np.zeros(2), [])


def _finish_link(body: Body, design_points: dict, com: np.ndarray, segments: list) -> Link:
    points = {key: Point(body, value - com) for key, value in design_points.items()}
    return Link(body, points, com, design_points, list(segments))
