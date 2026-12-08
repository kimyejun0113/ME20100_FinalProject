# ME20100 Final Project

**Same motor, highest jump: which leg mechanism should a jumping robot use?**

KAIST ME20100 (Programming for Mechanical Engineering Problem Solving), Fall 2026.

## 1. Problem

A one-legged robot has one motor with a linear torque-speed curve and must fit
in a given size. The motor turns a crank; a linkage turns that rotation into a
push of the foot against the ground.

* Which mechanism jumps highest: a single link, a four-bar, a six-bar, with or
  without a spring?
* Is the highest-jumping design the same as the "strongest" design, the one
  with the largest static foot force?

Each mechanism has different equations of motion. Instead of deriving them by
hand for every topology, the project contains a small planar rigid-body
simulator (`linkjump`) that builds and solves the equations from a list of
bodies and joints. The design study runs on top of it.

### Inputs and outputs

| | |
|---|---|
| **Inputs** (`configs/*.json`) | motor (stall torque, no-load speed), trunk mass, link mass per length, size box, design limits, optimizer settings, list of cases |
| **Design variables** | link lengths, pivot positions, foot position, crank start angle and travel, assembly branch, spring stiffness and preload (3 to 19 per case) |
| **Outputs** (`results/`) | best design of every case (`designs/*.json`), comparison table (`summary.md`), figures, jump animation, timing |

### Model and assumptions

* Planar rigid bodies. The trunk slides on a vertical rail.
* Links are uniform bars (mass per length given); the trunk is a point mass.
* The foot is one point on frictionless ground. The ground can push, not pull.
* Motor torque = stall torque x (1 - speed / no-load speed), clipped to
  [0, stall torque]. No motor inertia, no friction.
* Optional torsion spring in parallel with the motor, wound up before the jump.
  The motor must be able to hold it (limit C7).
* Jump height = rise of the centre of mass after the foot leaves the ground.
  In flight the centre of mass is ballistic, so it follows from the take-off
  velocity.
* Not modelled: collisions between links, friction, 3D effects, landing.

### Requirements

Functional

| | Requirement |
|---|---|
| F1 | Simulate one jump of any design of any topology and report height, take-off velocity, forces and energy |
| F2 | Reject infeasible designs and say which limit they break; end cleanly when no feasible design exists |
| F3 | Find the highest-jumping design of each topology |
| F4 | Find the largest-static-force design and compare its jump with F3 |
| F5 | Produce comparison figures and an animation |

Performance

| | Requirement | Where it is checked |
|---|---|---|
| P1 | Joints stay closed: constraint error < 1e-9 m | `tests/test_jump.py`, `test_pendulum.py`, `test_fourbar.py` |
| P2 | Energy balance: \|energy change - motor work\| / motor work < 1e-4 | `tests/test_jump.py`, `tests/test_system.py`, `results/summary.md` |
| P3 | Same configuration and seed gives the same design; spread between seeds is reported | `tests/test_system.py`, `tests/test_optimize.py`, `results/summary.md` |
| P4 | Height changes by < 0.1 % with a 100x tighter integrator tolerance | `tests/test_system.py`, `results/summary.md` |
| P5 | Total computation time is measured and reported | `results/summary.md` |

Design limits (a design that breaks one is infeasible)

| | Limit |
|---|---|
| C0 | crank travel at least 0.3 rad |
| C1 | the leg can be assembled over the whole stroke |
| C2 | transmission angle between 30 and 150 degrees |
| C3 | all joints and the foot stay inside a 0.15 m x 0.30 m box fixed to the trunk |
| C4 | horizontal foot travel at most 10 % of the trunk rise |
| C5 | the leg extends monotonically, by at least 30 mm |
| C6 | no joint goes below the ground |
| C7 | the motor can hold the crouched pose and can start the motion |

## 2. Program structure

```
configs/*.json
     |
     v
 study.py ----------------> results/ (designs, summary, figures, animation)
     |   for every case and seed
     v
 optimize.py   differential evolution (parallel), grid search for checking
     |   design vector x                       ^
     v                                         | cost
 problem.py    decode x, penalties, objective -+
     |
     +--> legs.py         x  ->  Leg (model + handles)   [links.py: mass properties]
     |
     +--> feasibility.py  limits C0..C7   <-- kinematics.py (stroke sweep)
     |                                    <-- statics.py    (holding torque)
     |
     +--> jump.py         stance simulation, take-off, jump height
                |
                v
      ------------------ engine (knows nothing about legs) ------------------
       model.py        bodies, points, Model (assembles all vectors/matrices)
       constraints.py  revolute joint, coordinate lock, ground contact
       compiled.py     vectorized evaluation of all constraints (fast path)
       forces.py       gravity, motor, torsion spring, point force
       assembly.py     Newton solve for a closed configuration
       dynamics.py     constrained equations of motion, integration, events
```

| Module | Responsibility |
|---|---|
| `model.py` | `Body`, `Point`, `Model`. Coordinates are (x, y, angle) of every body; joints are constraint equations. |
| `constraints.py` | Each joint type gives its residual, Jacobian and acceleration term. |
| `compiled.py` | Same equations for all joints at once with array operations. |
| `forces.py` | Force elements with generalized force, potential energy and power. |
| `assembly.py` | Close the mechanism from a rough pose (minimum-norm Newton). |
| `dynamics.py` | Solve for accelerations and joint forces, integrate, locate events, integrate motor work. |
| `statics.py` | Reactions that hold the mechanism still under a load. |
| `links.py` | Mass, centre of mass and inertia of a link drawn as bars. |
| `legs.py` | Topologies: single link, four-bar, six-bar. One builder function each. |
| `kinematics.py` | Quasi-static sweep of the stroke: height, leverage, transmission angles. |
| `feasibility.py` | Limits C0 to C7, each as a graded violation. |
| `jump.py` | One jump: stance simulation until take-off, jump height. |
| `problem.py` | Design vector to cost: penalties for infeasible designs, objective for feasible ones. |
| `optimize.py` | Differential evolution wrapper, grid search. |
| `study.py` | Run all cases of a configuration, save results. Command-line entry point. |
| `plots.py`, `animate.py` | Figures and animation from saved designs. |

### Why these methods

| Choice | Reason |
|---|---|
| Body coordinates + constraint equations (Lagrange multipliers) | One solver for every topology. A new mechanism is a new list of bodies and joints, not a new derivation. The multipliers are the joint forces, so the ground force needed for take-off comes for free. |
| Baumgarte stabilization | The constraints are enforced at acceleration level, so they drift. The stabilization terms pull the error back to zero and keep it below 1e-9 m. |
| DOP853 (8th-order Runge-Kutta, adaptive) | The motion is smooth and short; a high-order method reaches 1e-8 accuracy in a few hundred steps. Its dense output locates the take-off event accurately. |
| Motor work as an extra integrated state | Makes the energy balance exact to integrator accuracy, instead of estimating work from sampled output. |
| Differential evolution | The cost has jumps (feasible / infeasible), integer variables (assembly branch) and no gradient. It needs only cost values and evaluates a whole population at once, so it runs in parallel. |
| Graded penalties in three tiers | Almost no random design is feasible (0 of 20 000 random four-bars), so the optimizer needs a slope that leads from "cannot be assembled" to "moves" to "within limits". |
| Smallest static force over the stroke as "strongest" | The static force at one pose has no maximum: it grows without bound near a toggle position. The smallest force over the stroke is bounded and is what a designer would guarantee. |

## 3. How to run

Python 3.10 or newer.

```
pip install -r requirements.txt
```

Run the tests (about 1 minute; add `-m "not slow"` to skip the long ones):

```
pytest
```

Try the whole pipeline on a small case (about half a minute):

```
python -m linkjump.study --config configs/quick.json --output results_quick
```

Reproduce the results in `results/`:

```
python -m linkjump.study --config configs/default.json
```

Redraw the figures from the saved designs without optimizing again:

```
python -m linkjump.study --figures-only
```

Profile one design evaluation:

```
python scripts/profile_evaluation.py
```

Simulate one design in Python:

```python
from linkjump.legs import build_leg
from linkjump.jump import simulate_jump

leg = build_leg("single_link", {"crank_length": 0.15, "crank_start": -0.35, "crank_travel": -1.05})
jump = simulate_jump(leg)
print(jump.height, jump.takeoff_velocity, jump.end_reason)
```
