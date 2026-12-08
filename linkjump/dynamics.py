"""Constrained equations of motion and time integration.

Equations
---------
With M the (diagonal) mass matrix, Q the applied forces, Phi the constraints
and lam the Lagrange multipliers (the joint reaction forces):

    M a + Phi_q^T lam = Q          Newton's law for every body
    Phi_q a           = gamma      constraints, differentiated twice

Because M is diagonal, lam is found first from a small m x m system,

    (Phi_q M^-1 Phi_q^T) lam = Phi_q M^-1 Q - gamma

and then a = M^-1 (Q - Phi_q^T lam).

Drift
-----
The second equation only enforces the constraints at acceleration level, so
integration error makes the joints slowly drift apart. Baumgarte
stabilization replaces gamma by

    gamma - 2 alpha (Phi_q v) - beta^2 Phi

which turns any constraint error into a damped oscillator that decays to zero.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from scipy.integrate import solve_ivp

DEFAULT_STABILIZATION = (20.0, 20.0)  # (alpha, beta) in 1/s


def accelerations(
    model,
    q: np.ndarray,
    v: np.ndarray,
    t: float = 0.0,
    stabilization: tuple[float, float] = DEFAULT_STABILIZATION,
) -> tuple[np.ndarray, np.ndarray]:
    """Return (a, lam): coordinate accelerations and Lagrange multipliers."""
    mass = model.mass_vector()
    applied = model.applied_force(q, v, t)
    jac = model.jacobian(q)
    if jac.shape[0] == 0:
        return applied / mass, np.zeros(0)

    alpha, beta = stabilization
    rhs = model.gamma(q, v) - 2.0 * alpha * (jac @ v) - beta**2 * model.residual(q)
    jac_minv = jac / mass  # Phi_q M^-1
    lam = np.linalg.solve(jac_minv @ jac.T, jac_minv @ applied - rhs)
    return (applied - jac.T @ lam) / mass, lam


@dataclass
class Trajectory:
    """Result of a simulation. Row k of q, v, lam belongs to time t[k]."""

    t: np.ndarray
    q: np.ndarray
    v: np.ndarray
    lam: np.ndarray
    t_events: list = field(default_factory=list)
    n_rhs_evaluations: int = 0

    def energy(self, model) -> np.ndarray:
        return np.array([model.energy(q, v) for q, v in zip(self.q, self.v)])

    def constraint_error(self, model) -> np.ndarray:
        """Largest absolute constraint residual at every output time."""
        return np.array([np.max(np.abs(model.residual(q)), initial=0.0) for q in self.q])


def simulate(
    model,
    q0: np.ndarray,
    v0: np.ndarray,
    t_end: float,
    n_out: int = 201,
    events: tuple = (),
    rtol: float = 1e-10,
    atol: float = 1e-12,
    stabilization: tuple[float, float] = DEFAULT_STABILIZATION,
) -> Trajectory:
    """Integrate the model from t = 0 to `t_end`.

    `events` are functions f(t, q, v) whose zero crossings are located by the
    integrator. Give a function the attributes `terminal = True` and/or
    `direction = +1 / -1` to stop there or to select the crossing direction
    (same convention as scipy.integrate.solve_ivp).
    """
    n = model.n_coords
    q0 = np.asarray(q0, dtype=float)
    v0 = np.asarray(v0, dtype=float)
    _check_initial_state(model, q0, v0)

    def rhs(t, state):
        q, v = state[:n], state[n:]
        a, _ = accelerations(model, q, v, t, stabilization)
        return np.concatenate([v, a])

    solution = solve_ivp(
        rhs,
        (0.0, t_end),
        np.concatenate([q0, v0]),
        method="DOP853",
        t_eval=np.linspace(0.0, t_end, n_out),
        events=[_wrap_event(event, n) for event in events] or None,
        rtol=rtol,
        atol=atol,
    )
    if solution.status < 0:
        raise RuntimeError(f"integration failed: {solution.message}")

    q, v = solution.y[:n].T, solution.y[n:].T
    lam = np.array([accelerations(model, qk, vk, tk, stabilization)[1]
                    for tk, qk, vk in zip(solution.t, q, v)])
    return Trajectory(
        t=solution.t,
        q=q,
        v=v,
        lam=lam,
        t_events=list(solution.t_events) if solution.t_events is not None else [],
        n_rhs_evaluations=solution.nfev,
    )


def _check_initial_state(model, q0: np.ndarray, v0: np.ndarray, tol: float = 1e-8) -> None:
    position_error = np.max(np.abs(model.residual(q0)), initial=0.0)
    velocity_error = np.max(np.abs(model.jacobian(q0) @ v0), initial=0.0)
    if position_error > tol or velocity_error > tol:
        raise ValueError(
            f"initial state violates the constraints (position {position_error:.2e}, "
            f"velocity {velocity_error:.2e}); run assemble() / consistent_velocity() first"
        )


def _wrap_event(event, n: int):
    def wrapped(t, state):
        return event(t, state[:n], state[n:])

    wrapped.terminal = getattr(event, "terminal", False)
    wrapped.direction = getattr(event, "direction", 0)
    return wrapped
