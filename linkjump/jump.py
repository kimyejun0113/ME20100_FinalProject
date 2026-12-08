"""Simulate one jump of a leg and measure how high it goes.

Stance phase
------------
The leg starts at rest in its crouched pose and the motor pushes. The stance
simulation ends at the first of:

    liftoff      the ground force drops to zero (the ground cannot pull)
    stroke_end   the crank reaches the end of its travel (mechanical stop)
    collapsed    the motor is too weak and the crank is driven backwards
    timeout      nothing happened within `t_max`

Flight phase
------------
Once nothing pushes on the ground, the only external force is gravity, so the
centre of mass of the whole robot follows a ballistic path no matter what the
leg does (the stop at the end of the stroke is an internal impact and does not
change the total momentum either). The apex therefore follows directly from
the centre-of-mass velocity at the end of stance; no flight simulation is
needed.

Jump height
-----------
    height      = v_com^2 / (2 g)        rise of the centre of mass in flight
    stance_rise = rise of the centre of mass while the foot is on the ground
    apex_rise   = stance_rise + height   total rise from the crouched pose

`height` is the quantity that is optimized. The first version of this project
optimized `apex_rise` instead, and the optimizer answered with legs that just
stand up slowly: a long stroke gives a large stance_rise with almost no
flight. Standing up is not jumping, so only the ballistic part counts.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .dynamics import Trajectory, accelerations, simulate
from .legs import Leg

END_REASONS = ("liftoff", "stroke_end", "collapsed")
BACKDRIVE_TOLERANCE = 1e-3  # rad the crank may move backwards before "collapsed"


@dataclass
class JumpResult:
    height: float                # m, jump height: centre-of-mass rise in flight
    stance_rise: float           # m, centre-of-mass rise while on the ground
    apex_rise: float             # m, stance_rise + height
    takeoff_velocity: float      # m/s, vertical centre-of-mass velocity at end of stance
    stance_time: float           # s
    end_reason: str
    peak_ground_force: float     # N
    motor_work: float            # J
    energy_error: float          # J, |energy change - work| at end of stance
    normal_force: np.ndarray     # N, at every trajectory sample
    trajectory: Trajectory


def simulate_jump(leg: Leg, rtol: float = 1e-8, atol: float = 1e-10,
                  t_max: float = 1.0, n_out: int = 101) -> JumpResult:
    model = leg.model
    contact_rows = model.constraint_rows(leg.contact)
    i_crank = 3 * leg.crank.index + 2
    direction = leg.drive_direction

    def ground_force(t, q, v):
        return leg.contact.normal_force(accelerations(model, q, v, t)[1][contact_rows][0])

    ground_force.terminal, ground_force.direction = True, -1

    def stroke_remaining(t, q, v):
        return direction * (q[i_crank] - leg.crank_end)

    stroke_remaining.terminal, stroke_remaining.direction = True, 1

    def backdriven(t, q, v):
        return direction * (q[i_crank] - leg.crank_start) + BACKDRIVE_TOLERANCE

    backdriven.terminal, backdriven.direction = True, -1

    trajectory = simulate(model, leg.q0, np.zeros(model.n_coords), t_max, n_out=n_out,
                          events=(ground_force, stroke_remaining, backdriven),
                          rtol=rtol, atol=atol)
    end_reason = ("timeout" if trajectory.terminal_event is None
                  else END_REASONS[trajectory.terminal_event])

    stance_rise = (model.center_of_mass(trajectory.q[-1])[1]
                   - model.center_of_mass(trajectory.q[0])[1])
    takeoff_velocity = model.com_velocity(trajectory.v[-1])[1]
    height = max(takeoff_velocity, 0.0) ** 2 / (2.0 * leg.params.gravity)
    normal_force = -trajectory.lam[:, contact_rows.start]

    return JumpResult(
        height=height,
        stance_rise=stance_rise,
        apex_rise=stance_rise + height,
        takeoff_velocity=takeoff_velocity,
        stance_time=trajectory.t[-1],
        end_reason=end_reason,
        peak_ground_force=float(np.max(normal_force)),
        motor_work=float(trajectory.work[-1]),
        energy_error=float(abs(trajectory.energy_balance_error(model)[-1])),
        normal_force=normal_force,
        trajectory=trajectory,
    )
