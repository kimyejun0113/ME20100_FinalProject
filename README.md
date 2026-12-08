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
| C7 | the motor can hold the leg still at every pose of the stroke and can start the motion |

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

Run the tests (about 2 minutes; add `-m "not slow"` to skip the long ones):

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

## 4. Testing and validation

`pytest` runs 109 tests in about 2 minutes. They are organized in three levels.

### Unit tests: one component, known answer

| File | What is tested | Expected result |
|---|---|---|
| `test_constraints.py` | Jacobian and acceleration term of every joint type | equal to finite differences (1e-7) |
| `test_forces.py` | motor torque at stall, half speed, no-load, overspeed, back-driven | Ts, Ts/2, 0, 0, Ts; peak power Ts w0 / 4 |
| `test_legs.py` | mass, centre of mass, inertia of bar and triangle links | m L^2 / 12; density L^3 / 2 for an equilateral triangle |
| `test_legs.py` | dyad (circle intersection) on a 3-4-5 triangle, unreachable links | (1.8, +-2.4); error with the size of the gap |
| `test_legs.py` | every topology builds a closed mechanism with one degree of freedom | residual < 1e-12, DOF = 1, foot on the ground |
| `test_feasibility.py` | every limit C0 to C7 is triggered by a design made to break it | exactly that limit is reported |
| `test_optimize.py` | cost tiers | feasible < 0 < 1 <= limit broken < 10 <= jams < 20 <= cannot be built |
| `test_compiled.py` | vectorized constraint code against the reference code | identical to 1e-13 at random states |

### Integration tests: components working together

| File | Components | Reference | Pass criterion (measured value) |
|---|---|---|---|
| `test_pendulum.py` | joint + gravity + integrator | exact period (elliptic integral), amplitudes 1 to 170 degrees | relative error < 1e-7 (measured <= 1e-11) |
| `test_pendulum.py` | joint force | weight of a hanging bar | equal |
| `test_fourbar.py` | assembly + joints | closed-form four-bar position over a full crank turn | < 1e-10 m |
| `test_fourbar.py`, `test_pendulum.py` | dynamics | energy conservation over 5 s | relative drift < 1e-8 (measured 4e-9 J); joints closed to < 1e-9 m (measured 3e-11 m) |
| `test_forces.py` | motor + integrator | flywheel spin-up w0 (1 - exp(-t/tau)) | < 1e-8 rad/s |
| `test_forces.py` | spring + integrator | harmonic oscillator | < 1e-8 rad |
| `test_forces.py` | contact + event detection | block pulled up by F = c t leaves at t = m g / c | relative error < 1e-9 |
| `test_feasibility.py` | stroke sweep + statics | virtual work: holding torque = slope of potential energy; foot force = torque / leverage | relative error < 1e-8 |
| `test_jump.py` | **whole simulator** | **independent one-coordinate Lagrange model** (`tests/reference_1dof.py`) | height, take-off speed, stance time and crank trajectory agree to < 1e-6 (measured <= 3e-7) |
| `test_jump.py` | motor work integration | energy balance of the jump | error / work < 1e-8 |
| `test_jump.py` | limiting case | links 1000x lighter than the trunk: all work goes to the trunk | within 0.5 % |
| `test_optimize.py` | optimizer + cost | exhaustive 61 x 61 grid on a two-variable problem | not more than 1 % below the grid optimum (measured: 31.98 mm, grid 31.90 mm) |
| `test_optimize.py` | parallel evaluation | same seed, 1 and 4 processes | identical design |

The comparison with `reference_1dof.py` is the main evidence that the simulator
is right. The simulator describes a four-bar leg with 12 coordinates and 11
constraint equations; the reference describes the same leg with one coordinate
and closed-form geometry, and shares no code with the simulator.

### System tests: the complete program (`test_system.py`)

| Requirement | End-to-end test | Pass criterion |
|---|---|---|
| F1, F5 | run `configs/quick.json` through the command-line entry point | designs, summary, five figures and the animation are written |
| F2 | limits that no design can meet | run ends normally, reports "no feasible design" and the limit |
| F3 | optimized design against the first feasible design of the same run | feasible and not lower |
| P2 | energy balance of every reported design | error / motor work < 1e-4 |
| P3 | run the same configuration twice, with 4 and with 2 processes | same design, same height |
| P4 | reload a saved design file and simulate it again | same height; < 0.1 % change at another tolerance |

F4 (strongest design against highest-jumping design) is demonstrated by the
full study in section 5.

## 5. Results

All numbers come from `python -m linkjump.study --config configs/default.json`
(motor: 2 N m stall torque, 20 rad/s no-load speed, so 10 W peak power; trunk
1 kg; links 0.1 kg/m). Every case was optimized three times with different
random seeds; the table shows the best of the three. The full table is in
`results/summary.md`, the designs in `results/designs/`.

| Case | Jump height [mm] | Take-off speed [m/s] | Push time [ms] | Motor work [J] | Static foot force, smallest over the stroke [N] |
|---|---|---|---|---|---|
| Single link (no size limit) | 34.5 | 0.823 | 193 | 1.30 | 17.7 |
| Four-bar, first feasible design | 19.7 | 0.621 | 71 | 0.57 | 45.6 |
| Four-bar, max static force | 2.8 | 0.235 | 114 | 0.37 | 102.6 |
| **Four-bar, max jump** | **43.8** | 0.928 | 213 | 2.11 | 19.3 |
| Six-bar, max jump | 42.7 | 0.915 | 228 | 2.26 | 20.5 |
| Four-bar + spring, max jump | 270.7 | 2.304 | 103 | 0.46 | 12.2 |

![designs](results/figures/designs.png)
![comparison](results/figures/comparison.png)
![animation](results/jump.gif)

### What the results say

**1. The strongest leg is the worst jumper.** The max-force four-bar pushes with
at least 103 N at standstill, five times more than the max-jump four-bar
(19 N), and jumps 2.8 mm instead of 43.8 mm. The reason is in the motor figure
below: its large force comes from a small leverage (the trunk moves little per
radian of crank), so the crank must spin fast to move the trunk at all. The
motor runs at 18 to 20 rad/s, next to its no-load speed, where it has almost no
torque left.

**2. The best jumper keeps the motor at its peak-power speed.** A motor with a
linear torque-speed curve delivers its largest power, 10 W, at half the no-load
speed. The max-jump four-bar and six-bar reach 10 rad/s within 10 ms and stay
there until the leg is fully extended. The four-bar motor does 2.114 J of work
in 213 ms, 99 % of what 10 W for that time would give. The optimizer was only
asked for jump height; matching the load to the motor is what it found.

![motor](results/figures/motor.png)

**3. Without stored energy, the motor power limits the jump, whatever the
linkage.** A check that does not use the simulator: a mass m that is pushed up
with power P stops accelerating when P = m g v, so the take-off speed stays
below P / (m g) = 10 W / (1.05 kg x 9.81 m/s^2) = 0.97 m/s, a jump of 48 mm.
The four-bar reaches 0.928 m/s (43.8 mm, 91 % of that estimate). Of its
2.11 J, 1.66 J (78 %) lifts the robot by 161 mm while the foot is still on
the ground and only 0.45 J (21 %) is kinetic energy at take-off.

**4. A six-bar gives no advantage here.** Its best design jumps 42.7 mm and uses
the motor in the same way as the four-bar. Since the four-bar is already at
91 % of the power limit, seven more design variables have almost nothing left
to gain.

**5. A spring changes the answer, the linkage does not.** With a torsion spring
in parallel with the motor the same four-bar topology jumps 270.7 mm, six times
higher. The spring holds 4.76 J at the start (the motor winds it up slowly
before the jump; limit C7 guarantees that it can) and releases 3.73 J in
103 ms, an average of 36 W from a 10 W motor. After 74 ms the crank turns
faster than the no-load speed and the motor contributes nothing more. The
optimal preload (2.79 rad) is close to its upper bound (3 rad), so this height
is set by how large a spring is allowed, not by the linkage.

![forces](results/figures/forces.png)

### How far the optimized designs can be trusted

| Case | Variables | Height from seed 0 / 1 / 2 | Spread | Evaluations | Time [s] |
|---|---|---|---|---|---|
| Single link | 3 | 34.5 / 34.5 / 34.5 mm | 0.00 % | 22 725 | 116 |
| Four-bar, max jump | 10 | 43.82 / 43.85 / 43.82 mm | 0.07 % | 271 350 | 594 |
| Four-bar, max force | 10 | 101.5 / 102.5 / 102.6 N | 1.1 % | 271 350 | 532 |
| Four-bar + spring | 12 | 270.7 / 248.3 / 250.6 mm | 8.3 % | 325 620 | 781 |
| Six-bar, max jump | 17 | 36.7 / 42.6 / 42.7 mm | 14.1 % | 920 295 | 1991 |

![convergence](results/figures/convergence.png)

* Single link and four-bar: three independent runs end at the same design.
  These results can be taken as the optimum of the stated problem.
* Spring and six-bar: the runs do not agree, so the reported designs are the
  best found, not proven optima. One six-bar run stopped at 36.7 mm. The
  conclusions above do not depend on it: the six-bar cannot exceed the 48 mm
  power limit, and every spring run is five times above every run without a
  spring.
* The simulation itself is not the uncertain part. For every reported design
  the height changes by less than 1e-6 % with a 100 times tighter integrator
  tolerance, and the energy balance closes to 6e-11 of the motor work.

## 6. Computation time and profiling

Measured on a PC with 18 logical CPU cores, Python 3.12, 16 worker processes.

| | |
|---|---|
| Total time of the full study | 4015 s (67 min) |
| Design evaluations | 1 811 340 |
| Throughput | 451 evaluations per second |
| Worker time per evaluation | 35 ms (16 x 4015 s / 1 811 340) |
| Test suite | 109 tests, about 105 s |

Half of the time (1991 s) is the six-bar case: 17 variables need a population
of 255 and more generations.

### Profiling one design evaluation

`python scripts/profile_evaluation.py` times one evaluation (feasibility check
plus jump simulation) and prints a `cProfile` table. Raw output is in
`results/profile_reference.txt` and `results/profile_vectorized.txt`.

First version: every joint computes its own terms through `Point` objects.

```
 ncalls  tottime  cumtime  function
 177465    0.359    0.523  model.py (rotation)
  63240    0.221    0.494  model.py (Point.jacobian)
 263955    0.205    0.205  numpy.array
  48600    0.188    0.325  model.py (Point.centripetal)
  65575    0.177    0.373  model.py (Point.position)
   4160    0.079    1.566  dynamics.py (accelerations)
```

More than half of the time (1.19 s of 2.10 s, cumulative) went into the three
`Point` methods, which build small 2 x 2 rotation matrices and arrays one point
at a time: about 40 calls of `rotation` for every evaluation of the equations
of motion. The linear solve took under 4 %.

Change: `compiled.py` collects all joints of a model once and evaluates
residual, Jacobian and acceleration term for all of them with array operations
(one sine and cosine per body). `tests/test_compiled.py` checks that both
versions give the same numbers to 1e-13.

| Time per evaluation | Before | After | Speed-up |
|---|---|---|---|
| Four-bar (feasibility + jump) | 14.9 + 74.6 = 89.5 ms | 8.5 + 23.8 = 32.3 ms | 2.8x |
| Six-bar (feasibility + jump) | 22.8 + 90.6 = 113.4 ms | 11.3 + 20.6 = 31.9 ms | 3.6x |

After the change the time is spread over `accelerations` (assembling and
solving the linear system), the vectorized constraint code and the
least-squares solves of the stroke sweep; no single function dominates. The
number of right-hand-side evaluations (341 for the four-bar jump) is already
small because of the 8th-order integrator, so further gains would have to come
from the per-call overhead of NumPy on these small matrices (12 to 21
unknowns), for example with compiled code. That was not needed: the whole
study runs in about an hour.

## 7. Differences from the proposal

| Proposal | Final program | Reason |
|---|---|---|
| Four-bar leg only, equations of motion derived for one coordinate | Single link, four-bar, six-bar, optional spring, on a general planar simulator | The question was widened from "which four-bar" to "which mechanism". The one-coordinate model was kept as the independent reference in the tests. |
| Jump height = rise of the centre of mass from the crouch to the apex | Rise after take-off only | With the first definition the optimizer found legs that only stand up slowly (207 mm "jump" with 181 mm of it on the ground). |
| Max-force design = largest static force in the start pose | Largest value of the smallest static force over the stroke | The start-pose force has no maximum; it grows without bound near a toggle position. |
| C7: motor can hold the start pose | Motor can hold every pose of the stroke | Needed so that the motor can wind up the spring by itself. |
| All designs obey the size box | The single link is exempt from the box and foot-slide limits | A single bar cannot satisfy them at all; it is kept as a reference only. |

## 8. Limitations

* The trunk is on a vertical rail and the foot is frictionless, so balance and
  foot slip are not part of the problem.
* The motor has no rotor inertia and no gearbox losses. With a real geared
  motor the reflected rotor inertia would matter in a 0.2 s push.
* Links are bars with a fixed mass per length; strength and joint loads are
  not checked (the 183 N peak ground force of the max-force design is not
  compared with any allowable load).
* The spring result depends on the allowed spring size (finding 5 above).
* Six-bar and spring optimizations are not converged to a single design
  (section 5).
