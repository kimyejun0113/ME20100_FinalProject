"""Find a configuration and velocity that satisfy the constraints.

A mechanism described by a rough sketch does not close exactly. `assemble`
moves the bodies by the smallest amount that makes every joint close.
"""

from __future__ import annotations

import numpy as np


class AssemblyError(RuntimeError):
    """The constraints cannot be satisfied (e.g. the links are too short to reach)."""


def assemble(
    model,
    q_guess: np.ndarray,
    extra: tuple = (),
    tol: float = 1e-12,
    max_iter: int = 50,
) -> np.ndarray:
    """Solve Phi(q) = 0 by Newton's method, starting from `q_guess`.

    There are more coordinates than equations, so each Newton step is the
    minimum-norm solution of Phi_q @ dq = -Phi (least squares). That keeps the
    result close to the guess, which is what selects the assembly branch.

    `extra` holds temporary constraints that are not part of the model, such
    as a CoordinateLock that sets the crank angle.
    """
    q = np.array(q_guess, dtype=float)
    for _ in range(max_iter):
        phi = model.residual(q, extra)
        if np.max(np.abs(phi), initial=0.0) < tol:
            return q
        step = np.linalg.lstsq(model.jacobian(q, extra), -phi, rcond=None)[0]
        q += step
    raise AssemblyError(
        f"assembly did not converge: max constraint error "
        f"{np.max(np.abs(model.residual(q, extra))):.3e} after {max_iter} iterations"
    )


def consistent_velocity(model, q: np.ndarray, v_guess: np.ndarray) -> np.ndarray:
    """Closest velocity to `v_guess` that satisfies Phi_q @ v = 0."""
    jac = model.jacobian(q)
    v_guess = np.asarray(v_guess, dtype=float)
    if jac.shape[0] == 0:
        return v_guess.copy()
    correction = np.linalg.lstsq(jac, jac @ v_guess, rcond=None)[0]
    return v_guess - correction
