"""How much does an optimized design suffer from manufacturing errors?

An optimum that is stopped by design limits sits exactly on their boundary
(its active limits, see feasibility.py), so any error in the built leg is as
likely to push it over a limit as not. This module measures whether that
matters, in two ways:

* `sensitivities`: change of the jump height per unit change of each design
  variable, by central differences. It says which dimensions need tight
  tolerances.
* `monte_carlo`: build many legs whose lengths are each off by up to
  +-length_tolerance and whose angles (crank start, crank travel, spring
  wind-up) are each off by up to +-angle_tolerance, uniformly and
  independently, and simulate every one. It reports the spread of the jump
  height and by how much, in physical units, the limits are exceeded.

The spring stiffness and the integer assembly branches are not perturbed.
"""

from __future__ import annotations

import numpy as np

from .feasibility import DesignLimits, check_design
from .jump import simulate_jump
from .legs import GeometryError, build_leg
from .problem import DesignProblem

ANGLE_VARIABLES = ("crank_start", "crank_travel", "spring_preload")


def perturbed_variables(problem: DesignProblem) -> list[tuple[str, str]]:
    """(name, kind) of every variable that a manufacturing error changes;
    kind is "length" or "angle"."""
    kinds = []
    for variable in problem.variables:
        if variable.integer:
            continue
        if variable.length:
            kinds.append((variable.name, "length"))
        elif variable.name in ANGLE_VARIABLES:
            kinds.append((variable.name, "angle"))
    return kinds


def physical_excess(name: str, margin: float, limits: DesignLimits, stall_torque: float) -> tuple[float, str]:
    """How far a limit is exceeded, in the unit a designer would use. The
    margins of feasibility.py are normalized; this undoes the normalization."""
    excess = max(0.0, -margin)
    height = limits.box[3] - limits.box[2]
    if name == "C2_transmission":
        sine_limit = np.sin(np.radians(limits.transmission_min_deg))
        worst = np.degrees(np.arcsin(np.clip(sine_limit * (1.0 - excess), -1.0, 1.0)))
        return float(limits.transmission_min_deg - worst), "deg"
    if name in ("C3_box", "C6_ground"):
        return 1000.0 * excess * height, "mm"
    if name in ("C4_foot_slide", "C5_extension"):
        return 1000.0 * excess * limits.min_stroke, "mm"
    if name == "C7_torque":
        return excess * stall_torque, "N m"
    return excess, ""


def jump_of(problem: DesignProblem, values: dict) -> tuple[float | None, dict]:
    """Jump height of a design whether or not it meets the limits (a built leg
    jumps even if it is 0.1 deg past a design rule), and the margins of its
    limits. Height None: the leg cannot be assembled over the whole stroke."""
    try:
        leg = build_leg(problem.topology, values, problem.params)
    except GeometryError:
        return None, {}
    feasibility = check_design(leg, problem.limits)
    if feasibility.sweep is None or not feasibility.sweep.completed:
        return None, feasibility.margins
    return simulate_jump(leg, rtol=problem.rtol).height, feasibility.margins


def sensitivities(problem: DesignProblem, values: dict, length_step: float = 1e-4,
                  angle_step: float = np.radians(0.1)) -> dict[str, float]:
    """d(height)/d(variable) by central differences: metres of jump per metre
    for lengths, per radian for angles. A variable whose step breaks the
    assembly is left out."""
    result = {}
    for name, kind in perturbed_variables(problem):
        step = length_step if kind == "length" else angle_step
        heights = [jump_of(problem, {**values, name: values[name] + sign * step})[0] for sign in (1, -1)]
        if None not in heights:
            result[name] = (heights[0] - heights[1]) / (2.0 * step)
    return result


def monte_carlo(problem: DesignProblem, values: dict, samples: int = 300,
                length_tolerance: float = 0.5e-3, angle_tolerance: float = np.radians(1.0),
                seed: int = 0) -> dict:
    rng = np.random.default_rng(seed)
    kinds = perturbed_variables(problem)
    nominal, _ = jump_of(problem, values)
    stall = problem.params.stall_torque
    heights, within, broken = [], 0, 0
    excess: dict[str, list[float]] = {}
    unit: dict[str, str] = {}
    for _ in range(samples):
        perturbed = dict(values)
        for name, kind in kinds:
            tolerance = length_tolerance if kind == "length" else angle_tolerance
            perturbed[name] = values[name] + rng.uniform(-tolerance, tolerance)
        height, margins = jump_of(problem, perturbed)
        if height is None:
            broken += 1
            continue
        heights.append(height)
        violated = False
        for name, margin in margins.items():
            if margin < 0.0 and name != "C1_assembly":
                amount, unit[name] = physical_excess(name, margin, problem.limits, stall)
                excess.setdefault(name, []).append(amount)
                violated = True
        within += not violated
    heights_array = np.array(heights)
    return {
        "samples": samples,
        "length_tolerance": length_tolerance,
        "angle_tolerance": angle_tolerance,
        "nominal": nominal,
        "cannot_be_built": broken,
        "within_limits": within,
        "heights": heights,
        "mean": float(np.mean(heights_array)) if heights else None,
        "std": float(np.std(heights_array)) if heights else None,
        "p05": float(np.percentile(heights_array, 5)) if heights else None,
        "min": float(np.min(heights_array)) if heights else None,
        "max": float(np.max(heights_array)) if heights else None,
        "exceeded": {name: {"count": len(amounts), "worst": float(max(amounts)), "unit": unit[name]}
                     for name, amounts in excess.items()},
    }
