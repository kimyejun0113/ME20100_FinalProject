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

Work
----
The work done by non-conservative forces (the motor) is integrated as one
extra state, so energy(t) - energy(0) = work(t) can be checked to integrator
accuracy instead of being estimated afterwards from sampled output.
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
    residual, jac, gamma = model.constraint_terms(q, v)
    if jac.shape[0] == 0:
        return applied / mass, np.zeros(0)

    alpha, beta = stabilization
    rhs = gamma - 2.0 * alpha * (jac @ v) - beta**2 * residual
    jac_minv = jac / mass  # Phi_q M^-1
    lam = np.linalg.solve(jac_minv @ jac.T, jac_minv @ applied - rhs)
    return (applied - jac.T @ lam) / mass, lam


@dataclass
class Trajectory:
    """Result of a simulation. Row k of q, v, lam belongs to time t[k].

    `work[k]` is the work done by non-conservative forces from 0 to t[k].
    `terminal_event` is the index of the event that stopped the run, or None
    if it ran to `t_end`.
    """

    t: np.ndarray
    q: np.ndarray
    v: np.ndarray
    lam: np.ndarray
    work: np.ndarray
    t_events: list = field(default_factory=list)
    terminal_event: int | None = None
    n_rhs_evaluations: int = 0

    def energy(self, model) -> np.ndarray:
        return np.array([model.energy(q, v) for q, v in zip(self.q, self.v)])

    def energy_balance_error(self, model) -> np.ndarray:
        """energy(t) - energy(0) - work(t); zero for an exact solution."""
        energy = self.energy(model)
        return energy - energy[0] - self.work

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
    method: str = "DOP853",
) -> Trajectory:
    """Integrate the model from t = 0 until `t_end` or a terminal event.

    `method` is a scipy.integrate.solve_ivp method; DOP853 is used everywhere,
    the others only to compare integrators (scripts/benchmark.py).

    `events` are functions f(t, q, v) whose zero crossings are located by the
    integrator. Give a function the attributes `terminal = True` and/or
    `direction = +1 / -1` to stop there or to select the crossing direction
    (same convention as scipy.integrate.solve_ivp). The output holds `n_out`
    equally spaced samples between 0 and the time the run actually ended.
    """
    n = model.n_coords
    q0 = np.asarray(q0, dtype=float)
    v0 = np.asarray(v0, dtype=float)
    _check_initial_state(model, q0, v0)

    def rhs(t, state):
        q, v = state[:n], state[n : 2 * n]
        a, _ = accelerations(model, q, v, t, stabilization)
        return np.concatenate([v, a, [model.nonconservative_power(q, v, t)]])

    solution = solve_ivp(
        rhs,
        (0.0, t_end),
        np.concatenate([q0, v0, [0.0]]),
        method=method,
        dense_output=True,
        events=[_wrap_event(event, n) for event in events] or None,
        rtol=rtol,
        atol=atol,
    )
    if solution.status < 0:
        raise RuntimeError(f"integration failed: {solution.message}")

    t_events = list(solution.t_events) if solution.t_events is not None else []
    terminal_event = None
    if solution.status == 1:  # stopped by a terminal event
        terminal_event = max(
            (i for i, times in enumerate(t_events) if times.size),
            key=lambda i: t_events[i][-1],
        )

    t = np.linspace(0.0, solution.t[-1], n_out)
    states = solution.sol(t)
    states[:, -1] = solution.y[:, -1]  # exact end state, not the interpolated one
    q, v, work = states[:n].T, states[n : 2 * n].T, states[2 * n]
    lam = np.array([accelerations(model, qk, vk, tk, stabilization)[1]
                    for tk, qk, vk in zip(t, q, v)])
    return Trajectory(
        t=t,
        q=q,
        v=v,
        lam=lam,
        work=work,
        t_events=t_events,
        terminal_event=terminal_event,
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
        return event(t, state[:n], state[n : 2 * n])

    wrapped.terminal = getattr(event, "terminal", False)
    wrapped.direction = getattr(event, "direction", 0)
    return wrapped
