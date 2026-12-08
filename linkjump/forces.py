"""Force elements.

Every force class provides:

    generalized_force(model, q, v, t)   vector of length n_coords
    potential_energy(model, q)          scalar (0.0 for non-conservative forces)
"""

from __future__ import annotations

import numpy as np


class Gravity:
    """Uniform gravity in the -y direction."""

    def __init__(self, g: float = 9.81) -> None:
        self.g = g

    def generalized_force(self, model, q: np.ndarray, v: np.ndarray, t: float) -> np.ndarray:
        force = np.zeros(model.n_coords)
        force[1::3] = [-body.mass * self.g for body in model.bodies]
        return force

    def potential_energy(self, model, q: np.ndarray) -> float:
        return float(sum(body.mass * self.g * q[3 * body.index + 1] for body in model.bodies))
