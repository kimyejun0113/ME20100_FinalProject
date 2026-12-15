"""Manufacturing-error analysis (linkjump/robustness.py) and the per-case
overrides of the study configuration."""

import numpy as np
import pytest

from linkjump.feasibility import DesignLimits
from linkjump.problem import DesignProblem
from linkjump.robustness import jump_of, monte_carlo, perturbed_variables, physical_excess, sensitivities
from linkjump.study import design_limits, leg_parameters, sensitivity_per_unit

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
