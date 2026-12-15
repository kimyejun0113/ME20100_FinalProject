"""Motor, spring and ground contact against closed-form answers."""

import numpy as np
import pytest

from linkjump import (
    Body,
    CoordinateLock,
    Gravity,
    GroundContact,
    Model,
    Motor,
    Point,
    PointForce,
    RevoluteJoint,
    TorsionSpring,
    accelerations,
    simulate,
    static_reactions,
)

STALL_TORQUE = 2.0
NO_LOAD_SPEED = 20.0
INERTIA = 0.05


def build_flywheel():
    """A wheel pinned to the ground at its centre of mass."""
    model = Model()
    wheel = model.add_body(Body("wheel", 1.0, INERTIA))
    model.add_constraint(RevoluteJoint(Point(None, (0.0, 0.0)), Point(wheel, (0.0, 0.0))))
    return model, wheel


# ---- motor ---------------------------------------------------------------
@pytest.mark.parametrize(
    "omega, expected",
    [
        (0.0, STALL_TORQUE),                 # stall
        (NO_LOAD_SPEED / 2, STALL_TORQUE / 2),
        (NO_LOAD_SPEED, 0.0),                # no-load speed
        (2 * NO_LOAD_SPEED, 0.0),            # never brakes above no-load speed
        (-5.0, STALL_TORQUE),                # current limit when back-driven
    ],
)
def test_motor_torque_speed_curve(omega, expected):
    _, wheel = build_flywheel()
    motor = Motor(None, wheel, STALL_TORQUE, NO_LOAD_SPEED)
    assert motor.torque(omega) == pytest.approx(expected)


@pytest.mark.parametrize(
    "omega, expected",
    [
        (NO_LOAD_SPEED / 2, STALL_TORQUE / 2),   # same curve below the no-load speed
        (1.5 * NO_LOAD_SPEED, -STALL_TORQUE / 2),  # brakes as a generator above it
        (3.0 * NO_LOAD_SPEED, -STALL_TORQUE),      # braking torque limited by the current limit
    ],
)
def test_braking_motor_continues_the_line_above_no_load_speed(omega, expected):
    _, wheel = build_flywheel()
    motor = Motor(None, wheel, STALL_TORQUE, NO_LOAD_SPEED, brakes=True)
    assert motor.torque(omega) == pytest.approx(expected)


def test_braking_motor_slows_a_wheel_spun_beyond_no_load_speed_back_to_it():
    """A wheel spinning at 3 w0 with a braking motor decelerates to w0 and stays there;
    with a free-wheeling motor it keeps its speed."""
    for brakes, expected in ((True, NO_LOAD_SPEED), (False, 3 * NO_LOAD_SPEED)):
        model, wheel = build_flywheel()
        model.add_force(Motor(None, wheel, STALL_TORQUE, NO_LOAD_SPEED, brakes=brakes))
        v0 = np.zeros(model.n_coords)
        v0[2] = 3 * NO_LOAD_SPEED
        # current-limited at -Ts down to 2 w0 (0.5 s), then exponential with tau = I w0 / Ts = 0.5 s
        trajectory = simulate(model, np.zeros(3), v0, 10.0)
        assert trajectory.v[-1, 2] == pytest.approx(expected, rel=1e-6)


def test_motor_peak_power_is_quarter_of_stall_torque_times_no_load_speed():
    _, wheel = build_flywheel()
    motor = Motor(None, wheel, STALL_TORQUE, NO_LOAD_SPEED)
    speeds = np.linspace(0.0, NO_LOAD_SPEED, 2001)
    power = [motor.torque(w) * w for w in speeds]
    assert max(power) == pytest.approx(STALL_TORQUE * NO_LOAD_SPEED / 4)


@pytest.mark.parametrize("direction", [1, -1])
def test_flywheel_spin_up_matches_exponential_solution(direction):
    """J dw/dt = Ts (1 - w/w0)  ->  w(t) = w0 (1 - exp(-t / tau)),  tau = J w0 / Ts."""
    model, wheel = build_flywheel()
    model.add_force(Motor(None, wheel, STALL_TORQUE, NO_LOAD_SPEED, direction))
    trajectory = simulate(model, np.zeros(3), np.zeros(3), 2.0)
    time_constant = INERTIA * NO_LOAD_SPEED / STALL_TORQUE
    expected = direction * NO_LOAD_SPEED * (1 - np.exp(-trajectory.t / time_constant))
    assert np.allclose(trajectory.v[:, 2], expected, atol=1e-8)
    # Everything the motor delivered must have become kinetic energy.
    assert np.max(np.abs(trajectory.energy_balance_error(model))) < 1e-9
    assert trajectory.work[-1] > 1.0


def test_motor_reaction_acts_on_stator():
    model = Model()
    stator = model.add_body(Body("stator", 1.0, 0.1))
    rotor = model.add_body(Body("rotor", 1.0, 0.1))
    motor = model.add_force(Motor(stator, rotor, STALL_TORQUE, NO_LOAD_SPEED, direction=-1))
    force = motor.generalized_force(model, np.zeros(6), np.zeros(6), 0.0)
    assert force[5] == pytest.approx(-STALL_TORQUE)
    assert force[2] == pytest.approx(STALL_TORQUE)
    assert force.sum() == pytest.approx(0.0)


# ---- spring --------------------------------------------------------------
def test_torsion_spring_oscillator_period_and_energy():
    """J th'' = -k th  ->  th(t) = th0 cos(sqrt(k/J) t)."""
    stiffness = 3.0
    model, wheel = build_flywheel()
    model.add_force(TorsionSpring(None, wheel, stiffness, rest_angle=0.2))
    q0 = np.array([0.0, 0.0, 0.7])
    trajectory = simulate(model, q0, np.zeros(3), 3.0)
    expected = 0.2 + 0.5 * np.cos(np.sqrt(stiffness / INERTIA) * trajectory.t)
    assert np.allclose(trajectory.q[:, 2], expected, atol=1e-8)
    energy = trajectory.energy(model)
    assert energy[0] == pytest.approx(0.5 * stiffness * 0.5**2)
    assert np.max(np.abs(energy - energy[0])) < 1e-9


# ---- ground contact ------------------------------------------------------
def build_block_on_ground(lift_rate):
    """A block on a vertical rail, resting on the ground, pulled up by F = lift_rate * t."""
    model = Model()
    block = model.add_body(Body("block", 2.0, 0.1))
    model.add_constraint(CoordinateLock(block, "x", 0.0))
    model.add_constraint(CoordinateLock(block, "theta", 0.0))
    contact = model.add_constraint(GroundContact(Point(block, (0.0, -0.1))))
    model.add_force(Gravity())
    model.add_force(PointForce(Point(block, (0.0, 0.0)), lambda t: np.array([0.0, lift_rate * t])))
    return model, contact, np.array([0.0, 0.1, 0.0])


def test_normal_force_of_resting_block_equals_weight():
    model, contact, q0 = build_block_on_ground(lift_rate=0.0)
    _, lam = accelerations(model, q0, np.zeros(3))
    normal = contact.normal_force(lam[model.constraint_rows(contact)][0])
    assert normal == pytest.approx(2.0 * 9.81)


def test_take_off_is_detected_when_normal_force_reaches_zero():
    """N(t) = m g - c t, so the block leaves the ground at t = m g / c."""
    lift_rate = 40.0
    model, contact, q0 = build_block_on_ground(lift_rate)
    rows = model.constraint_rows(contact)

    def normal_force(t, q, v):
        return contact.normal_force(accelerations(model, q, v, t)[1][rows][0])

    normal_force.terminal = True
    normal_force.direction = -1

    trajectory = simulate(model, q0, np.zeros(3), 5.0, events=(normal_force,))
    assert trajectory.terminal_event == 0
    assert trajectory.t[-1] == pytest.approx(2.0 * 9.81 / lift_rate, rel=1e-9)
    assert np.allclose(trajectory.q[:, 1], 0.1)  # it has not moved before take-off


# ---- statics -------------------------------------------------------------
def test_static_reactions_hold_a_resting_block():
    model, contact, q0 = build_block_on_ground(lift_rate=0.0)
    weight = model.forces[0].generalized_force(model, q0, np.zeros(3), 0.0)
    lam, unbalanced = static_reactions(model, q0, weight)
    assert unbalanced < 1e-12
    assert contact.normal_force(lam[model.constraint_rows(contact)][0]) == pytest.approx(2.0 * 9.81)


def test_static_reactions_report_a_load_that_cannot_be_held():
    model, _, q0 = build_block_on_ground(lift_rate=0.0)
    sideways_torque = np.array([0.0, 0.0, 1.0])
    model.constraints = [c for c in model.constraints if not isinstance(c, CoordinateLock)]
    _, unbalanced = static_reactions(model, q0, sideways_torque)
    assert unbalanced > 0.1
