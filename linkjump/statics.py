"""Static equilibrium: the reactions that hold a mechanism still under a load."""

from __future__ import annotations

import numpy as np


def static_reactions(model, q: np.ndarray, applied: np.ndarray, extra: tuple = ()) -> tuple[np.ndarray, float]:
    """Solve Phi_q^T lam = applied for the multipliers of the model constraints
    followed by the `extra` constraints.

    Returns (lam, unbalanced), where `unbalanced` is the largest generalized
    force left over. It is zero when the constraints can hold the load; a
    non-zero value means the mechanism would start to move.
    """
    jac = model.jacobian(q, extra)
    lam = np.linalg.lstsq(jac.T, applied, rcond=None)[0]
    unbalanced = float(np.max(np.abs(jac.T @ lam - applied), initial=0.0))
    return lam, unbalanced
