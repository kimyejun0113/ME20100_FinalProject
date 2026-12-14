"""Unit tests: link mass properties, dyad geometry and the leg builders."""

import numpy as np
import pytest

from linkjump.legs import GeometryError, LegParameters, build_leg, design_variables, dyad
from linkjump.links import make_block, make_link
from tests.designs import FOURBAR, SINGLE_LINK, SIXBAR, SPRING

DENSITY = 0.1
EXAMPLES = [("single_link", SINGLE_LINK), ("fourbar", FOURBAR), ("sixbar", SIXBAR)]


# ---- links -----------------------------------------------------------------
def test_bar_link_mass_properties():
    link = make_link("bar", {"P": (0, 0), "Q": (0.4, 0)}, [("P", "Q")], DENSITY)
    assert link.body.mass == pytest.approx(0.04)
    assert link.body.inertia == pytest.approx(0.04 * 0.4**2 / 12)
    assert np.allclose(link.com, [0.2, 0.0])


def test_triangle_link_mass_properties():
    """Equilateral triangle of three bars of length L: centre of mass at the
    centroid, inertia = (density * L^3) / 2."""
    side = 0.3
    corners = {"A": (0, 0), "B": (side, 0), "C": (side / 2, side * np.sqrt(3) / 2)}
    link = make_link("tri", corners, [("A", "B"), ("B", "C"), ("C", "A")], DENSITY)
    assert link.body.mass == pytest.approx(3 * DENSITY * side)
    assert np.allclose(link.com, [side / 2, side * np.sqrt(3) / 6])
    assert link.body.inertia == pytest.approx(DENSITY * side**3 / 2)


def test_zero_length_bars_are_ignored_and_empty_links_rejected():
    link = make_link("bar", {"P": (0, 0), "Q": (0.4, 0), "R": (0.4, 0)},
                     [("P", "Q"), ("Q", "R")], DENSITY)
    assert link.body.mass == pytest.approx(0.04)
    with pytest.raises(ValueError):
        make_link("nothing", {"P": (0, 0), "Q": (0, 0)}, [("P", "Q")], DENSITY)


def test_placement_puts_design_points_where_asked():
    from linkjump import Model

    model = Model()
    link = make_link("tri", {"A": (0, 0), "B": (0.2, 0), "C": (0.05, 0.1)},
                     [("A", "B"), ("B", "C"), ("C", "A")], DENSITY)
    model.add_body(link.body)
    q = np.array(link.placement((1.0, 2.0), np.pi / 2))
    assert np.allclose(link.points["A"].position(q), [1.0, 2.0])
    assert np.allclose(link.points["B"].position(q), [1.0, 2.2])
    assert np.allclose(link.points["C"].position(q), [0.9, 2.05])


def test_block_has_centre_of_mass_at_origin():
    block = make_block("trunk", 1.0, 0.01, {"hip": (0, 0), "pivot": (0.03, -0.02)})
    assert np.allclose(block.com, 0.0)
    assert np.allclose(block.points["pivot"].local, [0.03, -0.02])


# ---- dyad ------------------------------------------------------------------
def test_dyad_solves_3_4_5_triangle_on_both_branches():
    assert np.allclose(dyad((0, 0), 3.0, (5, 0), 4.0, +1), [1.8, 2.4])
    assert np.allclose(dyad((0, 0), 3.0, (5, 0), 4.0, -1), [1.8, -2.4])


def test_dyad_reports_how_far_the_links_are_from_reaching():
    with pytest.raises(GeometryError) as too_far:
        dyad((0, 0), 1.0, (4, 0), 1.0, 1)
    assert too_far.value.gap == pytest.approx(1.0)  # 2 m missing out of 2 m of links
    with pytest.raises(GeometryError) as too_close:
        dyad((0, 0), 3.0, (1, 0), 1.0, 1)
    assert too_close.value.gap > 0.0


# ---- builders --------------------------------------------------------------
@pytest.mark.parametrize("topology, values", EXAMPLES)
def test_built_leg_is_a_closed_one_degree_of_freedom_mechanism(topology, values):
    leg = build_leg(topology, values)
    model, q0 = leg.model, leg.q0
    assert np.max(np.abs(model.residual(q0))) < 1e-12       # every joint closes
    assert model.degrees_of_freedom(q0) == 1
    assert leg.foot.position(q0)[1] == pytest.approx(0.0)   # foot on the ground
    assert q0[3 * leg.trunk.index] == 0.0                   # trunk on the rail
    assert q0[3 * leg.crank.index + 2] == pytest.approx(leg.crank_start)


@pytest.mark.parametrize("topology, n_bodies", [("single_link", 2), ("fourbar", 4), ("sixbar", 6)])
def test_topologies_have_the_expected_number_of_bodies(topology, n_bodies):
    values = dict(EXAMPLES)[topology]
    assert len(build_leg(topology, values).model.bodies) == n_bodies


def test_total_mass_is_trunk_plus_bars():
    leg = build_leg("single_link", SINGLE_LINK)
    assert leg.model.total_mass() == pytest.approx(1.0 + 0.1 * 0.15)


def test_drive_direction_follows_the_sign_of_the_travel():
    forward = build_leg("single_link", {**SINGLE_LINK, "crank_start": -2.5, "crank_travel": 1.0})
    backward = build_leg("single_link", SINGLE_LINK)
    assert (forward.drive_direction, backward.drive_direction) == (1, -1)
    assert forward.crank_end == pytest.approx(-1.5)


def test_spring_is_wound_up_in_the_drive_direction():
    leg = build_leg("fourbar", {**FOURBAR, **SPRING})
    torque = leg.spring.generalized_force(leg.model, leg.q0, np.zeros(leg.model.n_coords), 0.0)
    crank_torque = torque[3 * leg.crank.index + 2]
    expected = SPRING["spring_stiffness"] * SPRING["spring_preload"]
    assert leg.drive_direction * crank_torque == pytest.approx(expected)
    assert build_leg("fourbar", FOURBAR).spring is None


def test_design_variable_lists():
    assert len(design_variables("single_link")) == 3
    assert len(design_variables("fourbar")) == 10
    assert len(design_variables("sixbar")) == 17
    assert len(design_variables("fourbar", spring=True)) == 12


def test_size_scale_stretches_only_lengths():
    base = {v.name: v for v in design_variables("fourbar", spring=True)}
    large = {v.name: v for v in design_variables("fourbar", spring=True, size_scale=1.5)}
    assert large["coupler_length"].high == pytest.approx(1.5 * base["coupler_length"].high)
    assert large["rocker_pivot_y"].low == pytest.approx(1.5 * base["rocker_pivot_y"].low)
    for name in ("crank_start", "crank_travel", "branch", "spring_stiffness", "spring_preload"):
        assert large[name] == base[name]


def test_bad_requests_are_rejected():
    with pytest.raises(KeyError):
        build_leg("eightbar", FOURBAR)
    with pytest.raises(KeyError):
        build_leg("fourbar", SINGLE_LINK)  # variables missing
    with pytest.raises(GeometryError):
        build_leg("fourbar", {**FOURBAR, "rocker_length": 0.02, "coupler_length": 0.02})


def test_parameters_are_passed_to_the_model():
    params = LegParameters(trunk_mass=2.0, stall_torque=3.0)
    leg = build_leg("single_link", SINGLE_LINK, params)
    assert leg.trunk.mass == 2.0
    assert leg.motor.stall_torque == 3.0
