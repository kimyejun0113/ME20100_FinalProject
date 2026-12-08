"""Search the design space: differential evolution, and a grid search to check it.

Why differential evolution
--------------------------
The cost has jumps (feasible / infeasible), flat regions, integer variables
(the assembly branch) and many local optima, and it comes from a simulation,
so no gradient is available. Differential evolution needs only cost values,
handles integers, and evaluates a whole population per generation, which
makes it easy to run in parallel.
"""

from __future__ import annotations

import itertools
import time
from dataclasses import dataclass, field

import numpy as np
from scipy.optimize import differential_evolution

from .problem import DesignProblem


@dataclass
class OptimizationResult:
    x: np.ndarray
    values: dict
    cost: float
    feasible: bool
    seed: int
    n_evaluations: int
    n_generations: int
    elapsed: float                          # s, wall clock
    history: list[float] = field(default_factory=list)   # best cost after each generation
    message: str = ""


def optimize(problem: DesignProblem, seed: int = 0, workers: int = 1,
             population: int = 20, max_generations: int = 200,
             tolerance: float = 1e-4, initial: np.ndarray | None = None) -> OptimizationResult:
    """Minimize the problem cost. The population holds `population` designs
    per design variable. `initial` optionally seeds the first population with
    known designs (rows); the rest is filled with random ones."""
    history: list[float] = []

    def record(intermediate_result) -> None:
        history.append(float(intermediate_result.fun))

    n_variables = len(problem.variables)
    init = "latinhypercube"
    if initial is not None:
        rng = np.random.default_rng(seed)
        low, high = np.array(problem.bounds).T
        init = rng.uniform(low, high, size=(population * n_variables, n_variables))
        init[: len(initial)] = initial

    start = time.perf_counter()
    result = differential_evolution(
        problem,
        problem.bounds,
        integrality=problem.integrality,
        seed=seed,
        popsize=population,
        maxiter=max_generations,
        tol=tolerance,
        mutation=(0.5, 1.0),
        recombination=0.7,
        init=init,
        polish=False,            # the cost is not smooth, a gradient polish would not help
        updating="deferred",     # required for parallel evaluation; also keeps
        workers=workers,         # the result independent of the number of workers
        callback=record,
    )
    elapsed = time.perf_counter() - start
    return OptimizationResult(
        x=result.x,
        values=problem.decode(result.x),
        cost=float(result.fun),
        feasible=bool(result.fun <= 0.0),
        seed=seed,
        n_evaluations=int(result.nfev),
        n_generations=int(result.nit),
        elapsed=elapsed,
        history=history,
        message=str(result.message),
    )


def grid_search(problem: DesignProblem, base_values: dict, free: dict[str, np.ndarray]):
    """Evaluate the cost on a full grid over the variables in `free`, with all
    other variables fixed at `base_values`.

    Returns (best_values, best_cost, costs), where `costs` has one axis per
    free variable. Used to check the optimizer on a problem small enough to
    search exhaustively.
    """
    names = list(free)
    shape = tuple(len(free[name]) for name in names)
    costs = np.empty(shape)
    for index in itertools.product(*(range(size) for size in shape)):
        values = dict(base_values)
        for name, i in zip(names, index):
            values[name] = float(free[name][i])
        costs[index] = problem(problem.encode(values))
    best = np.unravel_index(np.argmin(costs), shape)
    best_values = dict(base_values)
    for name, i in zip(names, best):
        best_values[name] = float(free[name][i])
    return best_values, float(costs[best]), costs
