"""The design problem (cost function) and the optimizer."""

import dataclasses

import numpy as np
import pytest

from linkjump.feasibility import DesignLimits
from linkjump.jump import simulate_jump
from linkjump.legs import build_leg
from linkjump.optimize import grid_search, optimize
from linkjump.problem import DesignProblem
from tests.designs import FOURBAR, SINGLE_LINK, SPRING

# A single bar cannot stay inside the size box and extend by the minimum
# stroke at the same time, so as a reference design it is exempt from the box
# and foot-slide limits.
SINGLE_LINK_LIMITS = DesignLimits(exempt=("C3_box", "C4_foot_slide"))


# ---- cost function (unit) --------------------------------------------------
def test_encode_decode_round_trip_and_integer_rounding():
    problem = DesignProblem("fourbar", spring=True)
    values = {**FOURBAR, **SPRING}
    x = problem.encode(values)
    assert problem.decode(x) == pytest.approx(values)
    x[[v.name for v in problem.variables].index("branch")] = 0.7
    assert problem.decode(x)["branch"] == 1.0
    assert len(problem.bounds) == len(x) == 12
    assert problem.integrality.sum() == 1


def test_feasible_cost_is_minus_jump_height():
    problem = DesignProblem("fourbar")
    evaluation = problem.evaluate(problem.encode(FOURBAR))
    expected = simulate_jump(build_leg("fourbar", FOURBAR)).height
    assert evaluation.feasible and evaluation.reasons == []
    assert evaluation.cost == pytest.approx(-expected)


def test_force_objective_uses_smallest_static_force_and_skips_the_simulation():
    problem = DesignProblem("fourbar", objective="force")
    x = problem.encode(FOURBAR)
    evaluation = problem.evaluate(x)
    assert evaluation.jump is None
    assert evaluation.cost == pytest.approx(-evaluation.min_static_force)
    assert evaluation.min_static_force <= evaluation.start_static_force
    assert problem.evaluate(x, simulate=True).jump is not None


def test_penalty_tiers_rank_infeasible_designs_by_how_far_they_get():
    problem = DesignProblem("fourbar")
    feasible = problem(problem.encode(FOURBAR))
    breaks_a_limit = DesignProblem("fourbar", limits=DesignLimits(slide_ratio=0.0))(problem.encode(FOURBAR))
    jams = problem(problem.encode({**FOURBAR, "crank_travel": -3.0}))
    cannot_be_built = problem(problem.encode({**FOURBAR, "rocker_length": 0.02, "coupler_length": 0.02}))
    assert feasible < 0.0 < 1.0 <= breaks_a_limit < 10.0 <= jams < 20.0 <= cannot_be_built


def test_fixed_variables_leave_the_search():
    problem = DesignProblem("single_link", fixed={"crank_length": 0.15})
    assert [v.name for v in problem.variables] == ["crank_start", "crank_travel"]
    assert problem.decode([-0.3, -1.0])["crank_length"] == 0.15
    with pytest.raises(KeyError):
        DesignProblem("single_link", fixed={"no_such_variable": 1.0})
    with pytest.raises(ValueError):
        DesignProblem("single_link", objective="speed")


# ---- optimizer (integration) -----------------------------------------------
@pytest.fixture(scope="module")
def small_problem():
    """Two free variables: small enough to search exhaustively."""
    return DesignProblem("single_link", limits=SINGLE_LINK_LIMITS, fixed={"crank_length": 0.15})


@pytest.fixture(scope="module")
def small_optimum(small_problem):
    return optimize(small_problem, seed=1, population=12, max_generations=40)


def test_optimizer_returns_a_feasible_design_better_than_the_example(small_problem, small_optimum):
    example = small_problem(small_problem.encode(SINGLE_LINK))
    assert small_optimum.feasible
    assert small_optimum.cost < example
    assert small_optimum.history == sorted(small_optimum.history, reverse=True)  # never gets worse


def test_optimizer_never_returns_a_design_that_breaks_a_limit(small_problem, small_optimum):
    evaluation = small_problem.evaluate(small_optimum.x)
    assert evaluation.feasible and evaluation.feasibility.total_violation == 0.0


@pytest.mark.slow
def test_optimizer_agrees_with_exhaustive_grid_search(small_problem, small_optimum):
    """Independent check of the optimizer: a 61 x 61 grid over both variables."""
    free = {"crank_start": np.linspace(-np.pi, np.pi, 61), "crank_travel": np.linspace(-3.0, 3.0, 61)}
    _, grid_cost, costs = grid_search(small_problem, {"crank_length": 0.15}, free)
    assert costs.shape == (61, 61)
    assert grid_cost < 0.0
    # The optimizer searches a continuum, so it may be slightly better than
    # the best grid point, but not worse by more than 1 %.
    assert small_optimum.cost <= grid_cost * 0.99
    assert small_optimum.cost == pytest.approx(grid_cost, rel=0.05)


@pytest.mark.slow
def test_same_seed_gives_the_same_design_serial_or_parallel(small_problem, small_optimum):
    parallel = optimize(small_problem, seed=1, population=12, max_generations=40, workers=4)
    assert parallel.cost == pytest.approx(small_optimum.cost, rel=1e-12)
    assert np.allclose(parallel.x, small_optimum.x)


def test_problem_without_feasible_designs_is_reported_not_crashed():
    impossible = dataclasses.replace(SINGLE_LINK_LIMITS, min_stroke=5.0)
    problem = DesignProblem("single_link", limits=impossible, fixed={"crank_length": 0.15})
    result = optimize(problem, seed=0, population=6, max_generations=3)
    assert not result.feasible
    assert result.cost >= 1.0
    assert "C5_extension" in problem.evaluate(result.x).reasons
