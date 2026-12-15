"""Leg topologies: turn a set of design variables into a simulator model.

Common to every leg
-------------------
* A trunk that slides on a vertical rail (x and theta locked). Its origin is
  the hip, where the motor sits.
* The motor acts between the trunk and the crank.
* The foot is a point on one of the links. It rests on frictionless ground.
* Optionally a torsion spring in parallel with the motor.

A topology only has to say which links exist, where the joints are, and where
the foot is. Adding a topology means writing one more `_build_*` function and
registering it in TOPOLOGIES; nothing in the solver changes.

Angles are measured counter-clockwise from the +x axis, with the trunk fixed
at theta = 0, so "crank angle" is both the absolute and the relative angle.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable

import numpy as np

from .constraints import CoordinateLock, GroundContact, RevoluteJoint
from .forces import Gravity, Motor, TorsionSpring
from .links import Link, make_block, make_link
from .model import Body, Model, Point, rotation


class GeometryError(ValueError):
    """The links cannot be connected at the start pose. `gap` (>0, relative)
    says by how much the two circles of a dyad miss each other."""

    def __init__(self, message: str, gap: float) -> None:
        super().__init__(message)
        self.gap = gap


@dataclass(frozen=True)
class LegParameters:
    """Everything that is given, i.e. not a design variable."""

    trunk_mass: float = 1.0          # kg
    trunk_inertia: float = 0.01      # kg m^2 (irrelevant on the rail, must be > 0)
    link_density: float = 0.1        # kg per metre of bar
    gravity: float = 9.81            # m/s^2
    stall_torque: float = 2.0        # N m
    no_load_speed: float = 20.0      # rad/s
    motor_brakes: bool = False       # above the no-load speed: brake (True) or free-wheel (False)


@dataclass(frozen=True)
class Variable:
    name: str
    low: float
    high: float
    integer: bool = False
    length: bool = False     # a length or position: its range scales with the size of the leg

    def scaled(self, factor: float) -> "Variable":
        if not self.length:
            return self
        return Variable(self.name, self.low * factor, self.high * factor, self.integer, True)


@dataclass
class Leg:
    """A leg ready to be simulated, plus the handles the analysis code needs."""

    topology: str
    values: dict
    params: LegParameters
    model: Model
    q0: np.ndarray
    trunk: Body
    crank: Body
    foot: Point
    contact: GroundContact
    motor: Motor
    spring: TorsionSpring | None
    drive_direction: int
    crank_start: float
    crank_end: float
    links: list[Link] = field(default_factory=list)
    joints: list[Point] = field(default_factory=list)            # one point per pin, and the foot
    transmission_pairs: list[tuple[Body, Body]] = field(default_factory=list)


def dyad(center_1, radius_1: float, center_2, radius_2: float, branch: int) -> np.ndarray:
    """Intersection of two circles: where two links pinned at `center_1` and
    `center_2` can be joined. `branch` (+1 / -1) picks the side of the line
    from center_1 to center_2 on which the joint lies."""
    center_1, center_2 = np.asarray(center_1, float), np.asarray(center_2, float)
    separation = center_2 - center_1
    distance = np.linalg.norm(separation)
    scale = radius_1 + radius_2
    if distance > radius_1 + radius_2:
        raise GeometryError("links are too short to reach each other", (distance - scale) / scale)
    if distance < abs(radius_1 - radius_2) or distance == 0.0:
        raise GeometryError("one link is too long to close the loop",
                            (abs(radius_1 - radius_2) - distance) / scale + 1e-9)
    along = (radius_1**2 - radius_2**2 + distance**2) / (2.0 * distance)
    height = np.sqrt(max(radius_1**2 - along**2, 0.0))
    unit = separation / distance
    normal = np.array([-unit[1], unit[0]])
    return center_1 + along * unit + branch * height * normal


def _direction_angle(start, end) -> float:
    delta = np.asarray(end) - np.asarray(start)
    return float(np.arctan2(delta[1], delta[0]))


class _LegAssembler:
    """Shared bookkeeping for the topology builders. Positions are given
    relative to the hip; `finish` then lifts the whole leg so that the foot
    touches the ground."""

    def __init__(self, params: LegParameters, trunk_points: dict) -> None:
        self.params = params
        self.model = Model()
        self.trunk = make_block("trunk", params.trunk_mass, params.trunk_inertia,
                                {"hip": (0.0, 0.0), **trunk_points})
        self.model.add_body(self.trunk.body)
        self.placements = {"trunk": (0.0, 0.0, 0.0)}
        self.links: list[Link] = []
        self.joints: list[Point] = []

    def add_link(self, link: Link, origin, angle: float) -> Link:
        self.model.add_body(link.body)
        self.placements[link.body.name] = link.placement(origin, angle)
        self.links.append(link)
        return link

    def pin(self, point_a: Point, point_b: Point) -> None:
        self.model.add_constraint(RevoluteJoint(point_a, point_b))
        self.joints.append(point_b)

    def finish(self, topology: str, values: dict, crank: Link, foot: Point,
               transmission_pairs: list, spring_on: bool) -> Leg:
        params, model = self.params, self.model
        start = values["crank_start"]
        travel = values["crank_travel"]
        direction = 1 if travel >= 0 else -1

        model.add_constraint(CoordinateLock(self.trunk.body, "x", 0.0))
        model.add_constraint(CoordinateLock(self.trunk.body, "theta", 0.0))
        contact = model.add_constraint(GroundContact(foot))
        model.add_force(Gravity(params.gravity))
        motor = model.add_force(Motor(self.trunk.body, crank.body, params.stall_torque,
                                      params.no_load_speed, direction, params.motor_brakes))
        spring = None
        if spring_on:
            # Wound up by `spring_preload` radians at the start pose, so it
            # pushes in the drive direction until it has unwound.
            rest_angle = start + direction * values["spring_preload"]
            spring = model.add_force(TorsionSpring(self.trunk.body, crank.body,
                                                   values["spring_stiffness"], rest_angle))

        q0 = model.coordinates(self.placements)
        q0[1::3] -= foot.position(q0)[1]  # lift everything: foot on the ground
        return Leg(
            topology=topology, values=dict(values), params=params, model=model, q0=q0,
            trunk=self.trunk.body, crank=crank.body, foot=foot, contact=contact,
            motor=motor, spring=spring, drive_direction=direction,
            crank_start=start, crank_end=start + travel,
            links=[self.trunk, *self.links], joints=[*self.joints, foot],
            transmission_pairs=transmission_pairs,
        )


# ---- topologies ------------------------------------------------------------
def _build_single_link(values: dict, params: LegParameters, spring_on: bool) -> Leg:
    """Reference design without a linkage: the motor turns one bar, and the
    tip of the bar is the foot."""
    asm = _LegAssembler(params, {})
    length = values["crank_length"]
    crank = asm.add_link(
        make_link("crank", {"O": (0, 0), "F": (length, 0)}, [("O", "F")], params.link_density),
        (0.0, 0.0), values["crank_start"])
    asm.pin(asm.trunk.points["hip"], crank.points["O"])
    return asm.finish("single_link", values, crank, crank.points["F"], [], spring_on)


def _build_fourbar_chain(asm: _LegAssembler, values: dict, coupler_points: dict):
    """Crank, coupler and rocker of a four-bar. `coupler_points` are extra
    named points on the coupler, in the coupler frame (origin at joint A,
    x axis towards joint B). Returns (crank, coupler, rocker)."""
    density = asm.params.link_density
    a, b, c = values["crank_length"], values["coupler_length"], values["rocker_length"]
    pivot = np.array([values["rocker_pivot_x"], values["rocker_pivot_y"]])
    start = values["crank_start"]

    joint_a = a * np.array([np.cos(start), np.sin(start)])
    joint_b = dyad(joint_a, b, pivot, c, _branch_sign(values["branch"]))

    crank = asm.add_link(make_link("crank", {"O": (0, 0), "A": (a, 0)}, [("O", "A")], density),
                         (0.0, 0.0), start)
    names = ["A", "B", *coupler_points]
    # A coupler with a third point is a rigid triangle of three bars.
    triangle = ([("A", "B")] if len(names) == 2 else
                [(names[i], names[(i + 1) % len(names)]) for i in range(len(names))])
    coupler = asm.add_link(
        make_link("coupler", {"A": (0, 0), "B": (b, 0), **coupler_points}, triangle, density),
        joint_a, _direction_angle(joint_a, joint_b))
    rocker = asm.add_link(make_link("rocker", {"O4": (0, 0), "B": (c, 0)}, [("O4", "B")], density),
                          pivot, _direction_angle(pivot, joint_b))

    asm.pin(asm.trunk.points["hip"], crank.points["O"])
    asm.pin(crank.points["A"], coupler.points["A"])
    asm.pin(coupler.points["B"], rocker.points["B"])
    asm.pin(asm.trunk.points["rocker_pivot"], rocker.points["O4"])
    return crank, coupler, rocker


def _build_fourbar(values: dict, params: LegParameters, spring_on: bool) -> Leg:
    """Four-bar leg: the foot is a point rigidly attached to the coupler."""
    asm = _LegAssembler(params, {"rocker_pivot": (values["rocker_pivot_x"], values["rocker_pivot_y"])})
    crank, coupler, rocker = _build_fourbar_chain(
        asm, values, {"F": (values["foot_x"], values["foot_y"])})
    return asm.finish("fourbar", values, crank, coupler.points["F"],
                      [(coupler.body, rocker.body)], spring_on)


def _build_sixbar(values: dict, params: LegParameters, spring_on: bool) -> Leg:
    """Six-bar leg (Stephenson type): a four-bar whose coupler carries a
    second pair of links. `shank` hangs from coupler point P, `link6` ties the
    shank to a third pivot on the trunk, and the foot is a point on the shank."""
    asm = _LegAssembler(params, {
        "rocker_pivot": (values["rocker_pivot_x"], values["rocker_pivot_y"]),
        "link6_pivot": (values["link6_pivot_x"], values["link6_pivot_y"]),
    })
    crank, coupler, rocker = _build_fourbar_chain(
        asm, values, {"P": (values["attach_x"], values["attach_y"])})

    density = params.link_density
    shank_length, link6_length = values["shank_length"], values["link6_length"]
    pivot6 = np.array([values["link6_pivot_x"], values["link6_pivot_y"]])
    _, _, coupler_angle = asm.placements["coupler"]
    joint_a = np.asarray(asm.placements["coupler"][:2]) - rotation(coupler_angle) @ coupler.com
    joint_p = joint_a + rotation(coupler_angle) @ coupler.design_points["P"]
    joint_c = dyad(joint_p, shank_length, pivot6, link6_length, _branch_sign(values["branch_2"]))

    shank = asm.add_link(
        make_link("shank",
                  {"P": (0, 0), "C": (shank_length, 0), "F": (values["foot_x"], values["foot_y"])},
                  [("P", "C"), ("C", "F"), ("F", "P")], density),
        joint_p, _direction_angle(joint_p, joint_c))
    link6 = asm.add_link(
        make_link("link6", {"O6": (0, 0), "C": (link6_length, 0)}, [("O6", "C")], density),
        pivot6, _direction_angle(pivot6, joint_c))
    asm.pin(coupler.points["P"], shank.points["P"])
    asm.pin(shank.points["C"], link6.points["C"])
    asm.pin(asm.trunk.points["link6_pivot"], link6.points["O6"])
    return asm.finish("sixbar", values, crank, shank.points["F"],
                      [(coupler.body, rocker.body), (shank.body, link6.body)], spring_on)


def _branch_sign(value: float) -> int:
    """Design variable 0 / 1  ->  assembly branch -1 / +1."""
    return 1 if value >= 0.5 else -1


# ---- registry --------------------------------------------------------------
# Ranges for the reference size (the 0.15 m x 0.30 m box in configs/default.json).
# Lengths and positions scale with `size_scale` (see design_variables).
# Positions of pivots on the trunk are limited to the box itself; link lengths
# to at most the box height; points on links (foot, attachment) to the same.
def _length(name: str, low: float = 0.02, high: float = 0.25) -> Variable:
    return Variable(name, low, high, length=True)


_STROKE = (Variable("crank_start", -np.pi, np.pi), Variable("crank_travel", -3.0, 3.0))
_FOURBAR = (
    _length("crank_length"),
    _length("coupler_length"),
    _length("rocker_length"),
    _length("rocker_pivot_x", -0.075, 0.075),
    _length("rocker_pivot_y", -0.25, 0.05),
    Variable("branch", 0, 1, integer=True),
)
_FOOT = (_length("foot_x", -0.25, 0.25), _length("foot_y", -0.25, 0.25))

SPRING_VARIABLES = (
    Variable("spring_stiffness", 0.0, 5.0),        # N m / rad
    Variable("spring_preload", 0.0, 2 * np.pi),    # rad of wind-up at the start pose (up to one turn)
)


@dataclass(frozen=True)
class Topology:
    name: str
    variables: tuple[Variable, ...]
    builder: Callable[[dict, LegParameters, bool], Leg]


TOPOLOGIES = {
    "single_link": Topology("single_link", (_length("crank_length"), *_STROKE),
                            _build_single_link),
    "fourbar": Topology("fourbar", (*_FOURBAR, *_FOOT, *_STROKE), _build_fourbar),
    "sixbar": Topology(
        "sixbar",
        (*_FOURBAR,
         _length("attach_x", -0.25, 0.25), _length("attach_y", -0.25, 0.25),
         _length("shank_length"), _length("link6_length"),
         _length("link6_pivot_x", -0.075, 0.075), _length("link6_pivot_y", -0.25, 0.05),
         Variable("branch_2", 0, 1, integer=True),
         *_FOOT, *_STROKE),
        _build_sixbar),
}


def design_variables(topology: str, spring: bool = False,
                     size_scale: float = 1.0) -> tuple[Variable, ...]:
    """Design variables of a topology with their search ranges. `size_scale`
    stretches every length range, for legs of another size (with a box
    scaled by the same factor)."""
    variables = TOPOLOGIES[topology].variables
    variables = (*variables, *SPRING_VARIABLES) if spring else variables
    return tuple(v.scaled(size_scale) for v in variables)


def build_leg(topology: str, values: dict, params: LegParameters = LegParameters()) -> Leg:
    """Build a leg. The spring is included when `values` has the spring variables.

    Raises GeometryError if the links cannot be connected at the start pose.
    """
    if topology not in TOPOLOGIES:
        raise KeyError(f"unknown topology '{topology}'; choose from {sorted(TOPOLOGIES)}")
    spring_on = "spring_stiffness" in values
    missing = [v.name for v in design_variables(topology, spring_on) if v.name not in values]
    if missing:
        raise KeyError(f"missing design variables for '{topology}': {missing}")
    return TOPOLOGIES[topology].builder(values, params, spring_on)
