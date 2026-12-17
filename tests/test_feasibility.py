"""Stroke sweep, static forces and the feasibility checks."""

import dataclasses

import numpy as np
import pytest

from linkjump import CoordinateLock, Gravity, static_reactions
from linkjump.feasibility import (DesignLimits, check_design, holding_torque,
                                  holding_torque_profile, static_foot_force)
from linkjump.kinematics import stroke_velocity, sweep_stroke
from linkjump.legs import LegParameters, build_leg
from tests.designs import FOURBAR, SINGLE_LINK, SIXBAR, SPRING
from tests.reference_1dof import ReferenceLeg

LIMITS = DesignLimits()


def violated(values, topology="fourbar", params=LegParameters(), **limit_changes):
    limits = dataclasses.replace(LIMITS, **limit_changes)
    return check_design(build_leg(topology, values, params), limits).reasons()


# ---- stroke sweep ----------------------------------------------------------
def test_single_link_sweep_matches_trigonometry():
    leg = build_leg("single_link", SINGLE_LINK)
    sweep = sweep_stroke(leg, 21)
    length, angle = SINGLE_LINK["crank_length"], sweep.crank_angle
    assert sweep.completed
    assert np.allclose(sweep.trunk_height, -length * np.sin(angle), atol=1e-10)
    assert np.allclose(sweep.foot_x, length * np.cos(angle), atol=1e-10)
    # height = -L sin(theta) and theta decreases with travel, so d(height)/d(travel) = L cos(theta)
    assert np.allclose(sweep.leverage, length * np.cos(angle), atol=1e-10)


def test_fourbar_sweep_matches_closed_form_geometry():
    leg = build_leg("fourbar", FOURBAR)
    sweep = sweep_stroke(leg, 21)
    reference = ReferenceLeg(FOURBAR)
    travel = np.abs(sweep.crank_angle - leg.crank_start)
    expected = [reference.poses(s)[0, 1] for s in travel]   # body 0 is the trunk
    assert np.allclose(sweep.trunk_height, expected, atol=1e-10)


def test_leverage_is_the_slope_of_trunk_height():
    leg = build_leg("fourbar", FOURBAR)
    sweep = sweep_stroke(leg, 201)
    travel = np.abs(sweep.crank_angle - leg.crank_start)
    slope = np.gradient(sweep.trunk_height, travel)
    assert np.allclose(sweep.leverage[5:-5], slope[5:-5], atol=1e-5)


def test_sweep_stops_where_the_leg_jams():
    leg = build_leg("fourbar", {**FOURBAR, "crank_travel": -3.0})
    sweep = sweep_stroke(leg, 31)
    assert not sweep.completed
    assert 0 < sweep.n_reached < 31


# ---- static forces ---------------------------------------------------------
@pytest.mark.parametrize("topology, values", [("single_link", SINGLE_LINK), ("fourbar", FOURBAR),
                                              ("sixbar", SIXBAR)])
def test_holding_torque_equals_gravity_torque_from_virtual_work(topology, values):
    """Holding torque * d(travel) must equal the gain in potential energy."""
    leg = build_leg(topology, values)
    weight = Gravity(leg.params.gravity).generalized_force(leg.model, leg.q0, None, 0.0)
    expected = -weight @ stroke_velocity(leg, leg.q0)
    assert holding_torque(leg) == pytest.approx(expected, rel=1e-9)
    assert holding_torque(leg) > 0.0  # gravity tries to fold the leg


@pytest.mark.parametrize("values", [FOURBAR, {**FOURBAR, **SPRING}])
def test_holding_torque_profile_agrees_with_lock_reaction_and_potential_energy(values):
    leg = build_leg("fourbar", values)
    sweep = sweep_stroke(leg, 41)
    profile = holding_torque_profile(leg, sweep)
    # Two independent ways to get the same number at the start pose ...
    assert profile[0] == pytest.approx(holding_torque(leg), rel=1e-9)
    # ... and along the stroke it must be the slope of the potential energy.
    travel = np.abs(sweep.crank_angle - leg.crank_start)
    energy = np.array([leg.model.potential_energy(q) for q in sweep.q])
    assert np.allclose(profile[3:-3], np.gradient(energy, travel)[3:-3], rtol=2e-2, atol=1e-3)


def test_spring_reduces_the_holding_torque_by_its_preload_torque():
    plain = holding_torque(build_leg("fourbar", FOURBAR))
    sprung = holding_torque(build_leg("fourbar", {**FOURBAR, **SPRING}))
    preload_torque = SPRING["spring_stiffness"] * SPRING["spring_preload"]
    assert sprung == pytest.approx(plain - preload_torque, rel=1e-9)


@pytest.mark.parametrize("topology, values", [("fourbar", FOURBAR), ("sixbar", SIXBAR)])
def test_static_foot_force_matches_joint_force_solution(topology, values):
    """Virtual work (torque / leverage) against a full static solution in
    which the trunk is held and the stalled motor pushes the foot down."""
    leg = build_leg(topology, values)
    sweep = sweep_stroke(leg, 11)
    force = static_foot_force(leg, sweep)
    rows = leg.model.constraint_rows(leg.contact)
    for k in (0, 5, 10):
        q = sweep.q[k]
        hold = CoordinateLock(leg.trunk, "y", q[3 * leg.trunk.index + 1])
        torque = leg.motor.generalized_force(leg.model, q, np.zeros(q.size), 0.0)
        lam, unbalanced = static_reactions(leg.model, q, torque, extra=(hold,))
        assert unbalanced < 1e-9
        assert leg.contact.normal_force(lam[rows][0]) == pytest.approx(force[k], rel=1e-8)


# ---- feasibility checks ----------------------------------------------------
@pytest.mark.parametrize("topology, values", [("fourbar", FOURBAR), ("sixbar", SIXBAR)])
def test_reference_designs_are_feasible(topology, values):
    result = check_design(build_leg(topology, values), LIMITS)
    assert result.ok, result.violations
    assert result.total_violation == 0.0


def test_each_limit_reports_its_own_violation():
    assert violated({**FOURBAR, "crank_travel": 0.1}) == ["C0_travel"]
    assert violated({**FOURBAR, "crank_travel": -3.0}) == ["C1_assembly"]
    assert violated(FOURBAR, transmission_min_deg=89.0) == ["C2_transmission"]
    assert violated(FOURBAR, box=(-0.01, 0.01, -0.01, 0.01)) == ["C3_box"]
    assert violated(FOURBAR, slide_ratio=0.0) == ["C4_foot_slide"]
    assert violated(FOURBAR, min_stroke=1.0) == ["C5a_stroke"]
    assert violated(FOURBAR, params=LegParameters(stall_torque=0.05)) == ["C7_torque"]


def test_spring_too_strong_for_the_motor_to_hold_is_rejected():
    stiff = {**FOURBAR, "spring_stiffness": 5.0, "spring_preload": 3.0}
    assert violated(stiff) == ["C7_torque"]


def test_single_link_slides_and_can_be_exempted():
    assert "C4_foot_slide" in violated(SINGLE_LINK, topology="single_link")
    exempt = violated(SINGLE_LINK, topology="single_link", exempt=("C4_foot_slide", "C3_box"))
    assert "C4_foot_slide" not in exempt


def test_violation_grows_with_distance_from_the_limit():
    def slide_violation(ratio):
        limits = dataclasses.replace(LIMITS, slide_ratio=ratio)
        return check_design(build_leg("single_link", SINGLE_LINK), limits).violations["C4_foot_slide"]

    assert slide_violation(0.05) > slide_violation(0.5) > 0.0


# ---- margins (how much room is left before each limit) ---------------------
def test_margins_of_a_feasible_design_are_positive():
    result = check_design(build_leg("fourbar", FOURBAR), LIMITS)
    assert result.ok
    assert set(result.margins) >= {"C0_travel", "C2_transmission", "C3_box", "C4_foot_slide",
                                   "C5a_stroke", "C5b_leverage", "C6_ground", "C7_torque"}
    assert all(value >= 0.0 for value in result.margins.values())


def test_margin_reaches_zero_exactly_at_the_limit():
    """Set the transmission limit to the design's own worst angle: the margin
    becomes zero and the limit is reported as active, but not violated."""
    leg = build_leg("fourbar", FOURBAR)
    sweep = sweep_stroke(leg)
    worst = np.degrees(np.arcsin(np.min(sweep.transmission_sine)))
    at_limit = check_design(leg, dataclasses.replace(LIMITS, transmission_min_deg=worst))
    assert at_limit.margins["C2_transmission"] == pytest.approx(0.0, abs=1e-9)
    assert "C2_transmission" in at_limit.active()
    beyond = check_design(leg, dataclasses.replace(LIMITS, transmission_min_deg=worst + 5.0))
    assert beyond.violations["C2_transmission"] == pytest.approx(-beyond.margins["C2_transmission"])
    assert beyond.violations["C2_transmission"] > 0.0
