"""Manufacturing-error analysis (linkjump/robustness.py) and the per-case
overrides of the study configuration."""

import numpy as np
import pytest

from linkjump.feasibility import DesignLimits
from linkjump.problem import DesignProblem
from linkjump.robustness import (jump_of, monte_carlo, perturbed_variables, physical_excess,
                                 physical_margin, sensitivities, sensitivity_per_unit, worst_case)
from linkjump.study import design_limits, leg_parameters

from .designs import FOURBAR, SINGLE_LINK

SINGLE = DesignProblem("single_link", limits=DesignLimits(exempt=("C3_box", "C4_foot_slide")))


def test_only_lengths_and_angles_are_perturbed():
    problem = DesignProblem("fourbar", spring=True)
    kinds = dict(perturbed_variables(problem))
    assert kinds["crank_length"] == kinds["foot_x"] == kinds["rocker_pivot_y"] == "length"
    assert kinds["crank_start"] == kinds["spring_preload"] == "angle"
    assert "branch" not in kinds and "spring_stiffness" not in kinds


def test_zero_tolerance_reproduces_the_nominal_design_every_time():
    result = monte_carlo(SINGLE, SINGLE_LINK, samples=4, length_tolerance=0.0, angle_tolerance=0.0)
    assert result["heights"] == pytest.approx([result["nominal"]] * 4, rel=1e-12)
    assert result["within_limits"] == 4 and result["std"] == pytest.approx(0.0, abs=1e-15)


def test_monte_carlo_is_reproducible_with_the_same_seed():
    first = monte_carlo(SINGLE, SINGLE_LINK, samples=5, seed=3)
    again = monte_carlo(SINGLE, SINGLE_LINK, samples=5, seed=3)
    assert first["heights"] == again["heights"]


def test_sensitivity_predicts_a_small_change_of_the_height():
    """First-order check: h(x + d) - h(x) = sensitivity * d for a 0.3 mm change."""
    problem = DesignProblem("fourbar")
    nominal, _ = jump_of(problem, FOURBAR)
    slopes = sensitivities(problem, FOURBAR)
    for name in ("crank_length", "rocker_length"):
        changed, _ = jump_of(problem, {**FOURBAR, name: FOURBAR[name] + 3e-4})
        assert changed - nominal == pytest.approx(slopes[name] * 3e-4, rel=0.05), name


def test_sensitivity_units_mm_per_mm_and_mm_per_degree():
    per_unit = sensitivity_per_unit({"crank_length": 0.2, "crank_start": 0.18})
    assert per_unit["crank_length"] == pytest.approx(0.2)
    assert per_unit["crank_start"] == pytest.approx(0.18 * 1000 * np.pi / 180)


def test_physical_excess_undoes_the_normalized_margins():
    limits = DesignLimits(transmission_min_deg=30.0, box=(-0.075, 0.075, -0.25, 0.05), min_stroke=0.03)
    sine = np.sin(np.radians(30.0))
    margin = (np.sin(np.radians(25.0)) - sine) / sine       # worst angle 25 deg: 5 deg short
    assert physical_excess("C2_transmission", margin, limits, 2.0) == pytest.approx((5.0, "deg"))
    assert physical_excess("C3_box", -0.01, limits, 2.0) == pytest.approx((3.0, "mm"))
    assert physical_excess("C4_foot_slide", -0.1, limits, 2.0) == pytest.approx((3.0, "mm"))
    assert physical_excess("C7_torque", -0.05, limits, 2.0) == pytest.approx((0.1, "N m"))
    assert physical_excess("C3_box", 0.2, limits, 2.0)[0] == 0.0   # not exceeded


def test_each_part_of_the_extension_limit_has_its_own_unit():
    """Regression test: a leg with plenty of stroke but too little leverage
    used to be reported as 'stroke short by x mm'."""
    limits = DesignLimits(min_stroke=0.03, min_leverage=0.005)
    assert physical_margin("C5a_stroke", -0.1, limits, 2.0) == pytest.approx((-3.0, "mm"))
    assert physical_margin("C5b_leverage", -0.2, limits, 2.0) == pytest.approx((-1.0, "mm/rad"))
    assert physical_margin("C2_transmission", 0.0, limits, 2.0) == pytest.approx((0.0, "deg"))
    assert physical_margin("C0_travel", 1.0, DesignLimits(min_crank_travel=np.radians(10)), 2.0) \
        == pytest.approx((10.0, "deg"))


def test_worst_case_with_zero_tolerance_is_the_nominal_design():
    result = worst_case(DesignProblem("fourbar"), FOURBAR, length_tolerance=0.0, angle_tolerance=0.0,
                        max_exhaustive=0)
    for entry in result["limits"].values():
        assert entry["worst_corner"] == pytest.approx(entry["nominal"], abs=1e-9)
    assert result["height_worst_corner"] == pytest.approx(result["height_nominal"], rel=1e-12)


def test_linear_stack_up_finds_the_worst_of_all_corners():
    """For small errors the margins are close to linear, so the corner the
    linearization picks must be the worst of all 2^9 corners, and the linear
    prediction must be close to its exact value. The corners must also be at
    least as bad as any random sample inside the tolerance box."""
    problem = DesignProblem("fourbar")
    result = worst_case(problem, FOURBAR, length_tolerance=0.1e-3, angle_tolerance=np.radians(0.2))
    assert result["corners"] == 2 ** 9 and result["unbuildable_corners"] == 0
    transmission = result["limits"]["C2_transmission"]
    assert transmission["unit"] == "deg"
    assert transmission["worst_corner"] == pytest.approx(transmission["all_corners_worst"], abs=1e-6)
    loss = transmission["nominal"] - transmission["worst_corner"]
    assert loss > 0.0
    assert transmission["nominal"] - transmission["predicted"] == pytest.approx(loss, rel=0.1)
    samples = monte_carlo(problem, FOURBAR, samples=20, length_tolerance=0.1e-3,
                          angle_tolerance=np.radians(0.2), seed=1)
    worst_sampled = samples["exceeded"].get("C2_transmission", {"worst": -np.inf})["worst"]
    assert -transmission["all_corners_worst"] >= worst_sampled - 1e-9


def test_case_overrides_replace_single_limits_and_parameters():
    config = {"parameters": {"stall_torque": 2.0, "no_load_speed": 20.0},
              "limits": {"transmission_min_deg": 30.0, "slide_ratio": 0.1, "box": [-0.1, 0.1, -0.2, 0.0]}}
    case = {"limits": {"transmission_min_deg": 35.0}, "parameters": {"motor_brakes": True}, "size_scale": 2.0}
    limits = design_limits(config, case)
    assert limits.transmission_min_deg == 35.0 and limits.slide_ratio == 0.1
    assert limits.box == pytest.approx((-0.2, 0.2, -0.4, 0.0))
    params = leg_parameters(config, case)
    assert params.motor_brakes and params.stall_torque == 2.0
    assert not leg_parameters(config).motor_brakes
