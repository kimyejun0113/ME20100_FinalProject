"""Point-mass yardsticks (linkjump/theory.py): closed forms, limits, and the
simulator staying below them."""

import numpy as np
import pytest
from scipy.integrate import quad, solve_ivp

from linkjump.jump import simulate_jump
from linkjump.legs import LegParameters, build_leg
from linkjump.theory import PointMassRobot, jump_height
from tests.designs import FOURBAR, SINGLE_LINK, SIXBAR

ROBOT = PointMassRobot(mass=1.05, stall_torque=2.0, no_load_speed=20.0)


def test_power_limit_values():
    assert ROBOT.peak_power == pytest.approx(10.0)
    assert ROBOT.power_limited_speed == pytest.approx(10.0 / (1.05 * 9.81))
    assert ROBOT.power_limited_height == pytest.approx(ROBOT.power_limited_speed**2 / (2 * 9.81))


def test_ideal_stroke_closed_form_matches_quadrature():
    """y(v) = integral of m u^2 / (P - m g u) du from 0 to v."""
    m, p, g = ROBOT.mass, ROBOT.peak_power, ROBOT.gravity
    for v in (0.05, 0.3, 0.7, 0.95):
        numeric, _ = quad(lambda u: m * u**2 / (p - m * g * u), 0.0, v, epsabs=1e-14, epsrel=1e-12)
        assert ROBOT.ideal_stroke(v) == pytest.approx(numeric, rel=1e-10)


def test_ideal_speed_matches_time_integration():
    """Push with F = P / v from (almost) rest and read the speed at the end of the stroke."""
    m, p, g, stroke = ROBOT.mass, ROBOT.peak_power, ROBOT.gravity, 0.12
    v0 = 1e-4                                    # F = P / v is infinite at v = 0
    y0 = float(ROBOT.ideal_stroke(v0))

    def rhs(_, state):
        return [state[1], p / (m * state[1]) - g]

    def end(_, state):
        return state[0] - stroke
    end.terminal = True
    solution = solve_ivp(rhs, (0, 10), [y0, v0], events=end, rtol=1e-12, atol=1e-14)
    assert ROBOT.ideal_takeoff_speed(stroke) == pytest.approx(solution.y_events[0][0][1], rel=1e-8)


def test_short_stroke_limit():
    """For a short stroke gravity does not matter yet: m v^3 / (3 P) = s."""
    stroke = 1e-10   # v ~ 1 mm/s: the gravity term is 0.1 % of the stroke
    expected = (3 * ROBOT.peak_power * stroke / ROBOT.mass) ** (1 / 3)
    assert ROBOT.ideal_takeoff_speed(stroke) == pytest.approx(expected, rel=1e-3)


def test_long_stroke_approaches_power_limit():
    speeds = [ROBOT.ideal_takeoff_speed(s) for s in (0.05, 0.1, 0.2, 0.5, 2.0)]
    assert np.all(np.diff(speeds) > 0)
    assert speeds[-1] < ROBOT.power_limited_speed
    assert speeds[-1] == pytest.approx(ROBOT.power_limited_speed, rel=1e-6)


def test_very_long_stroke_returns_the_power_limited_speed():
    # Regression: beyond a few metres the root lies within 1e-15 of the
    # power-limited speed and the root finder found no sign change.
    for stroke in (5.0, 100.0):
        speed = ROBOT.ideal_takeoff_speed(stroke)
        assert speed < ROBOT.power_limited_speed
        assert speed == pytest.approx(ROBOT.power_limited_speed, rel=1e-14)


def test_constant_ratio_reaches_its_terminal_speed():
    """On a long stroke the speed settles where force = weight:
    v = r w0 (1 - m g r / Ts)."""
    ratio = 0.07
    terminal = ratio * 20.0 * (1 - 1.05 * 9.81 * ratio / 2.0)
    assert ROBOT.constant_ratio_takeoff_speed(5.0, ratio) == pytest.approx(terminal, rel=1e-9)


def test_best_constant_ratio_on_a_long_stroke():
    """The terminal speed is largest for r = Ts / (2 m g), where it equals the
    power-limited speed: the motor then runs at w0 / 2."""
    ratio, speed = ROBOT.best_constant_ratio(5.0)
    assert ratio == pytest.approx(2.0 / (2 * 1.05 * 9.81), rel=1e-3)
    assert speed == pytest.approx(ROBOT.power_limited_speed, rel=1e-6)


def test_too_large_ratio_cannot_lift():
    assert ROBOT.constant_ratio_takeoff_speed(0.1, 2.0 / (1.05 * 9.81) * 1.01) == 0.0


@pytest.mark.parametrize("stroke", [0.02, 0.05, 0.1, 0.2, 0.4])
def test_constant_ratio_never_beats_the_ideal(stroke):
    _, constant = ROBOT.best_constant_ratio(stroke)
    assert constant < ROBOT.ideal_takeoff_speed(stroke)


def test_ideal_leverage_keeps_motor_at_half_no_load_speed():
    heights = np.array([0.01, 0.05, 0.1])
    speeds = np.array([ROBOT.ideal_takeoff_speed(y) for y in heights])
    assert np.allclose(speeds / ROBOT.ideal_leverage(heights), 10.0)


def test_jump_height_of_negative_speed_is_zero():
    assert jump_height(-1.0) == 0.0
    assert jump_height(1.0, 10.0) == pytest.approx(0.05)


@pytest.mark.parametrize("topology, values", [
    ("single_link", SINGLE_LINK), ("fourbar", FOURBAR), ("sixbar", SIXBAR)])
def test_simulated_legs_stay_below_the_ideal(topology, values):
    """No leg, of any topology, may beat the ideal transmission over the same
    rise of the centre of mass. The leg's links only add losses."""
    leg = build_leg(topology, values, LegParameters())
    jump = simulate_jump(leg)
    robot = PointMassRobot.from_parameters(leg.params, leg.model.total_mass())
    assert jump.takeoff_velocity < robot.ideal_takeoff_speed(jump.stance_rise)
    assert jump.takeoff_velocity < robot.power_limited_speed
