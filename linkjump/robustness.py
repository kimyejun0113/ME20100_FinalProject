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
* `worst_case`: tolerance stack-up. Random samples rarely hit the worst
  combination of errors, so "no violation in 200 samples" is not a guarantee.
  Each margin is linearized (central differences), every error is set to the
  end of its tolerance band that lowers that margin, and the design is checked
  again at that corner. When there are few variables, all 2^n corners are
  also checked, which validates the linear prediction.

The spring stiffness and the integer assembly branches are not perturbed.
"""

from __future__ import annotations

import itertools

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


def physical_margin(name: str, margin: float, limits: DesignLimits, stall_torque: float) -> tuple[float, str]:
    """Room left before a limit (negative: by how much it is exceeded), in the
    unit a designer would use. The margins of feasibility.py are normalized;
    this undoes the normalization."""
    height = limits.box[3] - limits.box[2]
    if name == "C0_travel":
        return float(np.degrees(margin * limits.min_crank_travel)), "deg"
    if name == "C2_transmission":
        sine_limit = np.sin(np.radians(limits.transmission_min_deg))
        worst = np.degrees(np.arcsin(np.clip(sine_limit * (1.0 + margin), -1.0, 1.0)))
        return float(worst - limits.transmission_min_deg), "deg"
    if name in ("C3_box", "C6_ground"):
        return 1000.0 * margin * height, "mm"
    if name in ("C4_foot_slide", "C5a_stroke"):
        return 1000.0 * margin * limits.min_stroke, "mm"
    if name == "C5b_leverage":
        return 1000.0 * margin * limits.min_leverage, "mm/rad"
    if name == "C7_torque":
        return margin * stall_torque, "N m"
    return margin, ""


def physical_excess(name: str, margin: float, limits: DesignLimits, stall_torque: float) -> tuple[float, str]:
    """How far a limit is exceeded (0 if it is not), in physical units."""
    room, unit = physical_margin(name, margin, limits, stall_torque)
    return max(0.0, -room), unit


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


def _margins_of(problem: DesignProblem, values: dict) -> dict | None:
    """Normalized margins of every limit, or None if the leg cannot be
    assembled over its whole stroke."""
    try:
        leg = build_leg(problem.topology, values, problem.params)
    except GeometryError:
        return None
    feasibility = check_design(leg, problem.limits)
    if feasibility.sweep is None or not feasibility.sweep.completed:
        return None
    return {name: value for name, value in feasibility.margins.items() if name != "C1_assembly"}


def _corner(values: dict, kinds: list[tuple[str, str]], signs, tolerances: dict) -> dict:
    corner = dict(values)
    for (name, kind), sign in zip(kinds, signs):
        corner[name] = values[name] + sign * tolerances[kind]
    return corner


def worst_case(problem: DesignProblem, values: dict, length_tolerance: float = 0.5e-3,
               angle_tolerance: float = np.radians(1.0), max_exhaustive: int = 10) -> dict:
    """Tolerance stack-up of every limit (see the module docstring).

    For each limit: the nominal room, the room at the corner that the
    linearized margin predicts to be the worst, and, if the design has at
    most `max_exhaustive` perturbed variables, the worst room over all 2^n
    corners and how many corners break the limit. Rooms are in physical units
    (negative = exceeded). The jump height at its own predicted worst corner
    is reported too."""
    kinds = perturbed_variables(problem)
    tolerances = {"length": length_tolerance, "angle": angle_tolerance}
    stall = problem.params.stall_torque
    nominal = _margins_of(problem, values)
    if nominal is None:
        raise ValueError("the nominal design cannot be assembled")
    physical = lambda name, margin: physical_margin(name, margin, problem.limits, stall)

    # Linearize every margin: d(margin)/d(variable) * tolerance, by central differences
    # with a step of one tenth of the tolerance.
    slopes = {name: np.zeros(len(kinds)) for name in nominal}
    for i, (name, kind) in enumerate(kinds):
        step = 0.1 * tolerances[kind]
        if step == 0.0:
            continue
        plus = _margins_of(problem, {**values, name: values[name] + step})
        minus = _margins_of(problem, {**values, name: values[name] - step})
        if plus is None or minus is None:
            continue
        for limit in nominal:
            slopes[limit][i] = (plus[limit] - minus[limit]) / (2.0 * step) * tolerances[kind]

    limits = {}
    for limit, slope in slopes.items():
        signs = -np.sign(slope)                      # each error pushes this margin down
        at_corner = _margins_of(problem, _corner(values, kinds, signs, tolerances))
        room, unit = physical(limit, nominal[limit])
        limits[limit] = {
            "unit": unit,
            "nominal": room,
            "predicted": physical(limit, nominal[limit] - float(np.sum(np.abs(slope))))[0],
            "worst_corner": None if at_corner is None else physical(limit, at_corner[limit])[0],
            "corner": {name: int(sign) for (name, _), sign in zip(kinds, signs)},
        }

    exhaustive = len(kinds) <= max_exhaustive
    if exhaustive:
        worst = {limit: np.inf for limit in nominal}
        broken = {limit: 0 for limit in nominal}
        unbuildable = any_broken = 0
        for signs in itertools.product((-1.0, 1.0), repeat=len(kinds)):
            margins = _margins_of(problem, _corner(values, kinds, signs, tolerances))
            if margins is None:
                unbuildable += 1
                continue
            for limit, margin in margins.items():
                worst[limit] = min(worst[limit], margin)
                broken[limit] += margin < 0.0
            any_broken += min(margins.values()) < 0.0
        for limit, entry in limits.items():
            entry["all_corners_worst"] = physical(limit, worst[limit])[0]
            entry["corners_broken"] = broken[limit]

    slopes_height = sensitivities(problem, values)
    signs = [-np.sign(slopes_height.get(name, 0.0)) for name, _ in kinds]
    height_corner, _ = jump_of(problem, _corner(values, kinds, signs, tolerances))
    return {
        "variables": [name for name, _ in kinds],
        "corners": 2 ** len(kinds) if exhaustive else None,
        "unbuildable_corners": unbuildable if exhaustive else None,
        "corners_breaking_a_limit": any_broken if exhaustive else None,
        "limits": limits,
        "height_nominal": jump_of(problem, values)[0],
        "height_worst_corner": height_corner,
    }


# ---- settings and units used by the study and its summary ------------------
ROBUSTNESS_DEFAULTS = {"samples": 200, "length_tolerance": 0.5e-3, "angle_tolerance_deg": 1.0,
                       "seed": 0, "cases": []}


def robustness_settings(config: dict) -> dict:
    return {**ROBUSTNESS_DEFAULTS, **config.get("robustness", {})}


def sensitivity_per_unit(sensitivities: dict) -> dict:
    """Sensitivities in mm of jump per mm of length or per degree of angle."""
    return {name: value * (1000.0 * np.pi / 180.0 if name in ANGLE_VARIABLES else 1.0)
            for name, value in sensitivities.items()}
