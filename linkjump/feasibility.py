"""Decide whether a leg design is acceptable, and say why if it is not.

Each check returns a violation: 0.0 when the design passes, and a positive,
roughly normalized number that grows the further the design is from passing.
The graded value (instead of a plain yes/no) gives the optimizer a slope to
follow from an infeasible design towards the feasible region.

    C0 travel        crank travel is at least `min_crank_travel`
    C1 assembly      the leg can be assembled over the whole stroke
    C2 transmission  angle between force-transmitting links stays in
                     [transmission_min_deg, 180 - transmission_min_deg]
    C3 box           all joints and the foot stay inside the size box (fixed to the trunk)
    C4 foot slide    horizontal foot travel <= slide_ratio * trunk rise
    C5a stroke       the trunk rises by at least `min_stroke` over the stroke
    C5b leverage     the leg extends monotonically: leverage dy/dtheta stays
                     at least `min_leverage` at every pose
    C6 ground        no joint comes closer to the ground than `ground_clearance`
    C7 torque        the motor can hold the leg still at every pose of the
                     stroke (so it can crouch slowly and wind up the spring
                     on its own) and can start the motion from the crouch

Next to the violations, `margins` says how much room a design has left before
each limit, on the same scale (positive: room left, negative: violated). A
limit with a margin close to zero is *active*: it is what stops the optimizer
from going further, and relaxing it is what would improve the design.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .constraints import CoordinateLock
from .forces import Motor
from .kinematics import StrokeSweep, sweep_stroke
from .legs import Leg
from .statics import static_reactions


@dataclass(frozen=True)
class DesignLimits:
    min_crank_travel: float = 0.3          # rad
    transmission_min_deg: float = 30.0
    box: tuple[float, float, float, float] = (-0.075, 0.075, -0.25, 0.05)  # x_min, x_max, y_min, y_max (m, from the hip)
    slide_ratio: float = 0.10
    min_stroke: float = 0.03               # m
    min_leverage: float = 0.005            # m/rad
    ground_clearance: float = 0.0          # m, how far every joint must stay above the ground
    exempt: tuple[str, ...] = ()           # names of checks to skip


ACTIVE_MARGIN = 0.02   # a limit with less room than this (2 %) counts as active


@dataclass
class Feasibility:
    violations: dict[str, float] = field(default_factory=dict)
    margins: dict[str, float] = field(default_factory=dict)
    sweep: StrokeSweep | None = None
    holding_torque: float | None = None        # N m at the start pose, drive direction
    max_holding_torque: float | None = None    # N m, largest magnitude over the stroke

    @property
    def ok(self) -> bool:
        return all(value == 0.0 for value in self.violations.values())

    @property
    def total_violation(self) -> float:
        return float(sum(self.violations.values()))

    def reasons(self) -> list[str]:
        return [name for name, value in self.violations.items() if value > 0.0]

    def active(self, threshold: float = ACTIVE_MARGIN) -> list[str]:
        """Limits the design touches (margin below `threshold`)."""
        return [name for name, value in self.margins.items() if value < threshold]


def holding_torque(leg: Leg) -> float:
    """Motor torque, positive in the drive direction, that keeps the leg at
    rest in its start pose. It is found by locking the crank and reading the
    reaction of that lock under every load except the motor."""
    model, q = leg.model, leg.q0
    v = np.zeros(model.n_coords)
    load = sum(force.generalized_force(model, q, v, 0.0)
               for force in model.forces if not isinstance(force, Motor))
    lock = CoordinateLock(leg.crank, "theta", leg.crank_start)
    lam, _ = static_reactions(model, q, load, extra=(lock,))
    return -leg.drive_direction * lam[-1]


def holding_torque_profile(leg: Leg, sweep: StrokeSweep) -> np.ndarray:
    """Holding torque at every pose of the stroke, by virtual work: the motor
    torque times d(travel) must balance the work of all other loads, so
    torque = -(load . dq/d(travel))."""
    model = leg.model
    zero = np.zeros(model.n_coords)
    torque = np.empty(sweep.crank_angle.size)
    for k, q in enumerate(sweep.q):
        load = sum(force.generalized_force(model, q, zero, 0.0)
                   for force in model.forces if not isinstance(force, Motor))
        torque[k] = -load @ sweep.velocity[k]
    return torque


def static_foot_force(leg: Leg, sweep: StrokeSweep) -> np.ndarray:
    """Ground force the stalled motor alone can produce at each pose of the
    stroke (virtual work: torque * d(angle) = force * d(height))."""
    with np.errstate(divide="ignore"):
        return leg.params.stall_torque / sweep.leverage


def check_design(leg: Leg, limits: DesignLimits = DesignLimits(),
                 n_steps: int = 31) -> Feasibility:
    result = Feasibility()
    violations = result.violations

    margins = result.margins

    def limit(name: str, margin: float) -> None:
        margins[name] = float(margin)
        violations[name] = max(0.0, -float(margin))

    travel = abs(leg.crank_end - leg.crank_start)
    limit("C0_travel", (travel - limits.min_crank_travel) / limits.min_crank_travel)
    if violations["C0_travel"] > 0.0:
        return _apply_exemptions(result, limits)

    sweep = sweep_stroke(leg, n_steps)
    result.sweep = sweep
    violations["C1_assembly"] = 1.0 - sweep.n_reached / n_steps
    margins["C1_assembly"] = -violations["C1_assembly"] if not sweep.completed else 1.0
    if not sweep.completed:
        return _apply_exemptions(result, limits)

    sine_limit = np.sin(np.radians(limits.transmission_min_deg))
    worst_sine = np.min(sweep.transmission_sine, initial=1.0)
    limit("C2_transmission", (worst_sine - sine_limit) / sine_limit)

    x_min, x_max, y_min, y_max = limits.box
    x, y = sweep.joints[..., 0], sweep.joints[..., 1]
    outside = max(np.max(x_min - x), np.max(x - x_max), np.max(y_min - y), np.max(y - y_max))
    limit("C3_box", -outside / (y_max - y_min))

    rise = sweep.trunk_height[-1] - sweep.trunk_height[0]
    slide = np.ptp(sweep.foot_x)
    limit("C4_foot_slide", (limits.slide_ratio * max(rise, 0.0) - slide) / limits.min_stroke)

    limit("C5a_stroke", (rise - limits.min_stroke) / limits.min_stroke)
    limit("C5b_leverage", (np.min(sweep.leverage) - limits.min_leverage) / limits.min_leverage)

    # The foot (last joint) is on the ground by construction; check the others.
    lowest = np.min(y[:, :-1] + sweep.trunk_height[:, None], initial=np.inf)
    limit("C6_ground", min(lowest - limits.ground_clearance + 1e-9, y_max - y_min) / (y_max - y_min))

    torque = holding_torque_profile(leg, sweep)
    result.holding_torque = float(torque[0])
    result.max_holding_torque = float(np.max(np.abs(torque)))
    stall = leg.params.stall_torque
    limit("C7_torque", (stall - result.max_holding_torque) / stall)
    if result.holding_torque >= stall:  # exactly balanced also cannot start
        violations["C7_torque"] = max(violations["C7_torque"], 1e-6)

    return _apply_exemptions(result, limits)


def _apply_exemptions(result: Feasibility, limits: DesignLimits) -> Feasibility:
    for name in limits.exempt:
        if name in result.violations:
            result.violations[name] = 0.0
        result.margins.pop(name, None)
    return result
