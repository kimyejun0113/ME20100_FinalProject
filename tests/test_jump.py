"""Integration tests of the jump simulation.

The central one compares the simulator with the independent one-coordinate
model in reference_1dof.py. The others check conservation laws and limits.
"""

import numpy as np
import pytest

from linkjump.jump import simulate_jump
from linkjump.legs import LegParameters, build_leg
from tests.designs import FOURBAR, SINGLE_LINK, SIXBAR, SPRING
from tests.reference_1dof import ReferenceLeg

CASES = {
    "single_link": ("single_link", SINGLE_LINK),
    "fourbar": ("fourbar", FOURBAR),
    "single_link_spring": ("single_link", {**SINGLE_LINK, **SPRING}),
    "fourbar_spring": ("fourbar", {**FOURBAR, **SPRING}),
}


def tight_jump(topology, values, params=LegParameters()):
    leg = build_leg(topology, values, params)
    return leg, simulate_jump(leg, rtol=1e-10, atol=1e-12)


@pytest.mark.parametrize("case", CASES)
def test_simulator_matches_independent_one_coordinate_model(case):
    topology, values = CASES[case]
    leg, jump = tight_jump(topology, values)
    reference = ReferenceLeg(values).simulate()

    assert jump.end_reason == reference["end_reason"]
    assert jump.stance_time == pytest.approx(reference["stance_time"], rel=1e-6)
    assert jump.takeoff_velocity == pytest.approx(reference["takeoff_velocity"], rel=1e-6)
    assert jump.stance_rise == pytest.approx(reference["stance_rise"], rel=1e-6)
    assert jump.apex_rise == pytest.approx(reference["height"], rel=1e-6)
    assert jump.normal_force[0] == pytest.approx(reference["initial_ground_force"], rel=1e-6)

    i_crank = 3 * leg.crank.index + 2
    travel = leg.drive_direction * (jump.trajectory.q[:, i_crank] - leg.crank_start)
    expected = np.array([reference["travel_of_time"](t) for t in jump.trajectory.t])
    assert np.max(np.abs(travel - expected)) < 1e-6


@pytest.mark.parametrize("topology, values", [*CASES.values(), ("sixbar", SIXBAR)])
def test_motor_work_equals_energy_gain_and_joints_stay_closed(topology, values):
    leg, jump = tight_jump(topology, values)
    assert jump.motor_work > 0.1
    assert jump.energy_error / jump.motor_work < 1e-8
    assert np.max(jump.trajectory.constraint_error(leg.model)) < 1e-9


def test_ground_force_starts_above_weight_and_never_goes_negative():
    leg, jump = tight_jump("fourbar", FOURBAR)
    weight = leg.model.total_mass() * leg.params.gravity
    assert jump.normal_force[0] > weight      # the motor is pushing
    assert np.min(jump.normal_force) > -1e-6  # the ground never pulls


def test_liftoff_happens_exactly_when_ground_force_is_zero():
    _, jump = tight_jump("single_link", SINGLE_LINK)
    assert jump.end_reason == "liftoff"
    assert abs(jump.normal_force[-1]) < 1e-6


def test_jump_height_is_the_ballistic_rise_after_take_off():
    leg, jump = tight_jump("fourbar", FOURBAR)
    assert jump.height == pytest.approx(jump.takeoff_velocity**2 / (2 * leg.params.gravity))
    assert jump.apex_rise == pytest.approx(jump.stance_rise + jump.height)
    assert jump.stance_rise > 0.0


def test_result_does_not_depend_on_integrator_tolerance():
    leg = build_leg("fourbar", FOURBAR)
    loose = simulate_jump(leg, rtol=1e-8, atol=1e-10)
    tight = simulate_jump(leg, rtol=1e-10, atol=1e-12)
    assert loose.height == pytest.approx(tight.height, rel=1e-6)


def test_light_links_limit():
    """With links 1000 times lighter than the trunk, practically all of the
    motor work must end up in the trunk: m g * rise + 1/2 m v^2."""
    params = LegParameters(link_density=1e-3)
    leg, jump = tight_jump("fourbar", FOURBAR, params)
    link_mass_fraction = 1.0 - params.trunk_mass / leg.model.total_mass()
    assert link_mass_fraction < 1e-3
    trunk_velocity = jump.trajectory.v[-1, 3 * leg.trunk.index + 1]
    trunk_rise = jump.trajectory.q[-1, 3 * leg.trunk.index + 1] - leg.q0[3 * leg.trunk.index + 1]
    trunk_energy = params.trunk_mass * (params.gravity * trunk_rise + 0.5 * trunk_velocity**2)
    assert jump.motor_work == pytest.approx(trunk_energy, rel=5e-3)
    assert jump.takeoff_velocity == pytest.approx(trunk_velocity, rel=5e-3)


def test_motor_too_weak_to_lift_is_reported_as_collapsed():
    weak = LegParameters(stall_torque=0.05)
    _, jump = tight_jump("single_link", SINGLE_LINK, weak)
    assert jump.end_reason == "collapsed"
    assert jump.height == 0.0 and jump.stance_rise < 0.0


def test_stronger_motor_jumps_higher():
    _, normal = tight_jump("fourbar", FOURBAR)
    _, strong = tight_jump("fourbar", FOURBAR, LegParameters(stall_torque=3.0))
    assert strong.height > normal.height
