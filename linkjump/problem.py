"""The design problem: design vector in, one number (the cost) out.

This is the only place where the optimizer meets the physics. The cost is

    feasible design      -(what we want to maximize)        always <= 0
    infeasible design    a penalty                          always >= 1

so any feasible design beats any infeasible one. The penalty has three tiers,
because a design that fails early cannot even be checked further:

    20 + gap                 links cannot be connected at the start pose
    10 + violation           the leg jams somewhere along the stroke (or C0)
     1 + sum of violations   the leg moves, but breaks one or more limits

One requirement can only be checked by the jump simulation itself:

    C8 take-off   the stance ends with the foot leaving the ground (liftoff
                  or the end of the stroke) within `t_max` = 1 s. A leg whose
                  motor is too slow or too weak for its gearing is still
                  pushing after 1 s (or is pushed back): it does not jump.
                  Violation = fraction of the crank travel left unused.

Objectives
----------
"jump"   maximize the jump height from the dynamic simulation.
"force"  maximize the smallest static foot force over the stroke, i.e. the
         force the stalled motor is guaranteed to deliver at every pose.
         (Maximizing the force at the start pose alone has no finite answer:
         it grows without bound as the leg approaches a toggle position.)
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .feasibility import DesignLimits, Feasibility, check_design, static_foot_force
from .jump import JumpResult, simulate_jump
from .legs import GeometryError, Leg, LegParameters, build_leg, design_variables

OBJECTIVES = ("jump", "force")


@dataclass
class Evaluation:
    cost: float
    feasible: bool
    reasons: list[str] = field(default_factory=list)
    leg: Leg | None = None
    feasibility: Feasibility | None = None
    jump: JumpResult | None = None
    min_static_force: float | None = None     # N, smallest over the stroke
    start_static_force: float | None = None   # N, at the start pose


class DesignProblem:
    def __init__(self, topology: str, objective: str = "jump", spring: bool = False,
                 params: LegParameters = LegParameters(),
                 limits: DesignLimits = DesignLimits(),
                 rtol: float = 1e-8, fixed: dict | None = None,
                 size_scale: float = 1.0) -> None:
        """`fixed` holds design variables that are given a value and taken out
        of the search, e.g. to make a two-variable problem for a grid search.
        `size_scale` stretches the ranges of all lengths (use it together with
        a box scaled by the same factor in `limits`)."""
        if objective not in OBJECTIVES:
            raise ValueError(f"objective must be one of {OBJECTIVES}")
        self.topology = topology
        self.objective = objective
        self.spring = spring
        self.params = params
        self.limits = limits
        self.rtol = rtol
        self.fixed = dict(fixed or {})
        self.size_scale = size_scale
        all_variables = design_variables(topology, spring, size_scale)
        unknown = set(self.fixed) - {v.name for v in all_variables}
        if unknown:
            raise KeyError(f"cannot fix unknown variables: {sorted(unknown)}")
        self.variables = tuple(v for v in all_variables if v.name not in self.fixed)

    # ---- design vector <-> named values -----------------------------------
    @property
    def bounds(self) -> list[tuple[float, float]]:
        return [(v.low, v.high) for v in self.variables]

    @property
    def integrality(self) -> np.ndarray:
        return np.array([v.integer for v in self.variables])

    def decode(self, x) -> dict:
        values = {v.name: (float(round(xi)) if v.integer else float(xi))
                  for v, xi in zip(self.variables, x)}
        return {**self.fixed, **values}

    def encode(self, values: dict) -> np.ndarray:
        return np.array([values[v.name] for v in self.variables], dtype=float)

    # ---- evaluation --------------------------------------------------------
    def evaluate(self, x, simulate: bool | None = None, rtol: float | None = None) -> Evaluation:
        """Full evaluation of one design. `simulate=True` runs the jump even
        when the objective does not need it (for reporting)."""
        values = self.decode(x)
        try:
            leg = build_leg(self.topology, values, self.params)
        except GeometryError as error:
            return Evaluation(cost=20.0 + min(error.gap, 5.0), feasible=False, reasons=["C1_assembly"])

        feasibility = check_design(leg, self.limits)
        if not feasibility.ok:
            tier = 10.0 if feasibility.sweep is None or not feasibility.sweep.completed else 1.0
            return Evaluation(cost=tier + min(feasibility.total_violation, 8.0), feasible=False,
                              reasons=feasibility.reasons(), leg=leg, feasibility=feasibility)

        force = static_foot_force(leg, feasibility.sweep)
        evaluation = Evaluation(cost=0.0, feasible=True, leg=leg, feasibility=feasibility,
                                min_static_force=float(np.min(force)),
                                start_static_force=float(force[0]))
        if self.objective == "jump" or simulate:
            evaluation.jump = simulate_jump(leg, rtol=self.rtol if rtol is None else rtol)
            if self.objective == "jump" and not evaluation.jump.took_off:
                violation = max(evaluation.jump.stroke_left, 1e-6)
                evaluation.cost, evaluation.feasible = 1.0 + violation, False
                evaluation.reasons = ["C8_takeoff"]
                return evaluation
        evaluation.cost = (-evaluation.jump.height if self.objective == "jump"
                           else -evaluation.min_static_force)
        return evaluation

    def __call__(self, x) -> float:
        return self.evaluate(x).cost
