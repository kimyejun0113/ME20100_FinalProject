"""Simulate one jump of a leg and measure how high it goes.

Stance phase
------------
The leg starts at rest in its crouched pose and the motor pushes. The stance
simulation ends at the first of:

    liftoff      the ground force drops to zero (the ground cannot pull)
    stroke_end   the crank reaches the end of its travel (mechanical stop)
    collapsed    the motor is too weak and the crank is driven backwards
    timeout      the leg is still pushing on the ground after `t_max`

Only the first two are a jump. After "collapsed" or "timeout" the foot is
still on the ground (with "timeout" the leg is still pushing), so the
centre-of-mass velocity at that moment is not a take-off velocity and the
jump height is reported as 0; `DesignProblem` rejects such a design (C8).

Flight phase
------------
At "stroke_end" the crank hits a mechanical stop while the foot may still
press on the ground. The model assumes the stop is rigid and the foot leaves
the ground at that instant; the impact itself is not simulated. Once nothing
pushes on the ground, the only external force is gravity, so the
centre of mass of the whole robot follows a ballistic path no matter what the
leg does (the stop at the end of the stroke is an internal impact and does not
change the total momentum either). The apex therefore follows directly from
the centre-of-mass velocity at the end of stance; no flight simulation is
needed.

Jump height
-----------
    height      = v_com^2 / (2 g)        rise of the centre of mass in flight
                                         (not the clearance of the foot, which
                                         also depends on the leg pose in flight)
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
TAKEOFF_REASONS = ("liftoff", "stroke_end")   # the stance ended with the foot leaving the ground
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
    stroke_left: float = 0.0     # fraction of the crank travel not yet used at the end of stance

    @property
    def took_off(self) -> bool:
        return self.end_reason in TAKEOFF_REASONS


def simulate_jump(leg: Leg, rtol: float = 1e-8, atol: float = 1e-10,
                  t_max: float = 1.0, n_out: int = 101, method: str = "DOP853") -> JumpResult:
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
                          rtol=rtol, atol=atol, method=method)
    end_reason = ("timeout" if trajectory.terminal_event is None
                  else END_REASONS[trajectory.terminal_event])

    stance_rise = (model.center_of_mass(trajectory.q[-1])[1]
                   - model.center_of_mass(trajectory.q[0])[1])
    takeoff_velocity = model.com_velocity(trajectory.v[-1])[1]
    height = (max(takeoff_velocity, 0.0) ** 2 / (2.0 * leg.params.gravity)
              if end_reason in TAKEOFF_REASONS else 0.0)
    travel = leg.crank_end - leg.crank_start
    stroke_left = float(np.clip((leg.crank_end - trajectory.q[-1, i_crank]) / travel, 0.0, 1.0))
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
        stroke_left=stroke_left,
    )
