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
    first_feasible_x: np.ndarray | None = None   # first feasible best-of-generation design
    first_feasible_generation: int | None = None


def optimize(problem: DesignProblem, seed: int = 0, workers: int = 1,
             population: int = 20, max_generations: int = 200,
             tolerance: float = 1e-6, zoom_stages: int = 0,
             zoom_generations: int = 100, zoom_factor: float = 0.3,
             progress=None) -> OptimizationResult:
    """Minimize the problem cost.

    Stage 1 is a global search over the full bounds; the population holds
    `population` designs per design variable.

    Each of the `zoom_stages` that follow repeats the search inside a box
    around the best design found so far. The box is `zoom_factor` times
    smaller than the previous one in every variable. The best design is put
    into the new population, so a stage can never make the result worse.
    The global stage finds the right region; the zoom stages spend their
    evaluations on refining it instead of on designs far away.

    `progress(generation, total_generations, best_cost)` is called after every
    generation (for a progress bar); it does not change the result.
    """
    history: list[float] = []
    first_feasible: dict = {}

    total = max_generations + zoom_stages * zoom_generations

    def record(intermediate_result) -> None:
        history.append(float(intermediate_result.fun))
        if progress is not None:
            progress(len(history), total, history[-1])
        if intermediate_result.fun <= 0.0 and not first_feasible:
            first_feasible["x"] = np.array(intermediate_result.x)
            first_feasible["generation"] = len(history)

    def search(bounds, generations: int, stage: int, x0=None):
        return differential_evolution(
            problem,
            bounds,
            integrality=problem.integrality,
            seed=seed + 1000 * stage,
            popsize=population,
            maxiter=generations,
            tol=tolerance,
            mutation=(0.5, 1.0),
            recombination=0.7,
            x0=x0,
            polish=False,            # the cost is not smooth, a gradient polish would not help
            updating="deferred",     # required for parallel evaluation; also keeps
            workers=workers,         # the result independent of the number of workers
            callback=record,
        )

    low, high = np.array(problem.bounds, dtype=float).T
    integer = problem.integrality
    start = time.perf_counter()
    result = search(problem.bounds, max_generations, stage=0)
    n_evaluations, n_generations = int(result.nfev), int(result.nit)
    width = high - low
    for stage in range(1, zoom_stages + 1):
        width = width * zoom_factor
        box_low = np.where(integer, low, np.maximum(low, result.x - width / 2))
        box_high = np.where(integer, high, np.minimum(high, result.x + width / 2))
        result = search(list(zip(box_low, box_high)), zoom_generations, stage, x0=result.x)
        n_evaluations += int(result.nfev)
        n_generations += int(result.nit)
    elapsed = time.perf_counter() - start

    return OptimizationResult(
        x=result.x,
        values=problem.decode(result.x),
        cost=float(result.fun),
        feasible=bool(result.fun <= 0.0),
        seed=seed,
        n_evaluations=n_evaluations,
        n_generations=n_generations,
        elapsed=elapsed,
        history=history,
        message=str(result.message),
        first_feasible_x=first_feasible.get("x"),
        first_feasible_generation=first_feasible.get("generation"),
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
