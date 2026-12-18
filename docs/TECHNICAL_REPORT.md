# Technical report: LinkJump

**How much mechanism complexity is worth it? Design optimization and performance limits of a motor-driven jumping leg, and automatic design of the leg for another robot**

This is the full technical documentation: every derivation, table, figure and
test. Start with the [README](../README.md) (what the program does and how to
run it) or the short report [`REPORT.md`](../REPORT.md). [`QA.md`](QA.md)
answers the questions a reviewer would ask about the methods. Section numbers
here are the ones the code comments refer to.

**Short answer** (details in sections 6 and 10). The motor (10 W) limits the
jump, and the question is where design effort still pays off:

* **Q1: the strongest leg is the worst jumper (4 mm).** Its leverage is so small
  that the motor spins close to its no-load speed, where little torque is left. The
  best jumper keeps the motor at half its no-load speed, at full power.
* **Q2, Q3: in the conditions studied a four-bar is enough: 43.9 mm**, 99.8 % of a point-mass benchmark
  for the same stroke (section 2) and 91 % of the 48 mm the motor allows any
  leg. The optimizer found the ideal leverage curve on its own.
* **Q4: more complexity does not pay.** A six-bar (7 more variables) jumps
  42.7 mm: nothing is left to gain and its links are heavier. A 1.5x larger
  leg gains 0.1 mm; changing the transmission-angle rule from 20 to 40 deg
  changes the jump by 1.4 %. Even a gear with the best *constant* ratio would
  be only 2 % below the four-bar.
* **Q5: a different principle does: energy storage, 292 to 378 mm.** A spring
  wound up slowly by the motor removes the power limit. But one assumption
  decides the design: the best design for a motor that free-wheels above its
  no-load speed jumps 21 mm on a DC motor that brakes there; a design made for
  the braking motor jumps 292 mm on both.
* **Q6: making the optimum buildable costs 5.5 %.** Manufacturing errors
  (+-0.5 mm, +-1 deg) hardly change the height, but an optimum sits on its
  limits: 80 % of built optimal four-bars break a design rule, and 200 random
  samples are not enough to show that a margin works (a worst-case corner
  breaks the 35 deg design's "safe" margin). With margins on every limit, the
  four-bar jumps 41.5 mm and meets every rule at all 512 corners of
  the tolerance box and in all 200 random samples.

## 1. Problem

### 1.1 The question

A legged robot is built to walk and run. Seen one step at a time, both are a
leg that extends against the ground and sends the body off; a running step
also has a flight phase, like a small jump. The project isolates that single
push and simplifies it to a vertical jump on the spot. Forward speed, the
second leg and balance, which depend on control more than on link dimensions,
drop out; what is left is how well the leg passes the motor's power to the
body. The simplification has a price: repeated steps, forward motion and the
reuse of landing energy are not studied.

A small one-legged robot (1 kg body) has one electric motor (about 10 W) and
must jump as high as possible. The motor turns a crank at the hip; a leg
linkage turns that rotation into an extension of the leg that pushes the body
up. The leg must fit in a box of 15 cm x 30 cm.

The motor cannot be strong and fast at the same time: its torque falls
linearly from the stall torque at rest to zero at the no-load speed. The leg
decides how that torque and speed reach the body:

    force on the body = motor torque / leverage
    body speed        = motor speed  * leverage,     leverage = d(height) / d(crank angle)

A leg with a small leverage pushes hard but must spin the motor fast; a leg
with a large leverage moves the body quickly per radian but pushes weakly.
The leverage also changes along the stroke, and that change is set by the
link lengths and pivot positions. Choosing them is the design problem.

The intuitive answers are "make the leg strong" and "a more complex linkage
can do more". The program tests both with a chain of six questions, each one
following from the answer to the one before:

| | Question | How it is answered | Result |
|---|---|---|---|
| Q1 | **Is the strongest leg the best jumper?** | Optimize the four-bar once for the largest static foot force and once for the jump, and simulate both | 6.3 |
| Q2 | **Which mechanism jumps highest?** | Optimize a single link, a four-bar and a six-bar for the jump height, within the same box and design rules | 6.1 |
| Q3 | **How good is the best design, and how do we know?** | Compare every design with a point-mass benchmark that shares no code with the simulator (section 2); compare random seeds | 6.2, 6.8 |
| Q4 | **Do more links, a larger leg or looser rules help?** | Six-bar against four-bar; re-optimize with the box scaled 0.5 to 1.5; re-optimize with one design rule changed at a time | 6.2, 6.5, 6.6 |
| Q5 | **If the linkage is at its limit, what has to change?** | Add a torsion spring (energy stored before the jump), under two motor models | 6.5 |
| Q6 | **Does the optimum survive manufacturing?** | Monte Carlo over built legs, worst-case tolerance stack-up, and a design with margins on every limit | 6.7 |
| Q7 | **Can the program design the leg, and choose the motor, for another robot?** | Automatic design from a target jump height: a surrogate model (fitted to 24 optimized robots, tested on 8 unseen robots inside the fitted ranges and 8 outside them) screens a motor catalog, the leg is optimized for the chosen motor and checked against manufacturing errors | 6.9 |

Q1 to Q6 study one robot in depth. Q7 turns the program into a design tool
for other robots (four-bar legs, inside the ranges the surrogate was validated for, 6.9): *"my body weighs 0.85 kg, it must jump 100 mm, the leg must fit
in 150 x 300 mm: which motor, which leg, and can it be built?"* (section 4,
`python -m linkjump.app` or `python -m linkjump.design --target 100 ...`).

### 1.2 Inputs

The fixed inputs are in `configs/default.json`. The values describe a small
hobby-size robot; the method works for any values.

| Input | Value | Meaning, and why this value |
|---|---|---|
| `trunk_mass` | 1.0 kg | Body: battery, electronics, motor. The links add 2 to 7 % (four-bar: 4.7 %). |
| `stall_torque` | 2.0 N m | Motor (with its gearbox) torque at rest. |
| `no_load_speed` | 20 rad/s | Motor speed at zero torque (190 rpm). With the stall torque: 10 W peak power, a small geared DC motor. |
| `link_density` | 0.1 kg/m | Mass per metre of link, like a 10 mm x 4 mm aluminium bar. Longer links are heavier. |
| `gravity` | 9.81 m/s^2 | |
| `box` | 150 mm wide, from 250 mm below to 50 mm above the hip | Space the leg may use, fixed to the body (C3). |
| `transmission_min_deg` | 30 deg | Smallest angle between coupler and rocker (C2). Below it a linkage needs very large joint forces and locks up with friction; 30 to 40 deg is the usual rule. |
| `slide_ratio` | 10 % | The foot may slide sideways by at most 10 % of the body rise (C4): the leg must push straight down, so a real foot would not slip. |
| `min_stroke` | 30 mm | The leg must extend at least this much (C5a). |
| `min_leverage` | 5 mm/rad | The leg must keep extending at every pose (C5b). |
| `ground_clearance` | 0 mm | How far every joint must stay above the ground (C6); raised only in the robust design (6.7). |
| `min_crank_travel` | 0.3 rad | Excludes degenerate legs that barely move the crank (C0). |
| optimizer settings | see the file | Population, generations, number of random seeds. |
| cases | see the file | Which leg types and objectives to optimize, and the size sweep. |

The **design variables** are what the optimizer chooses. For the four-bar
leg (10 variables):

![design variables](../results/figures/variables.png)

| Variable | Range | Meaning |
|---|---|---|
| `crank_length` | 20 to 250 mm | O-A, turned by the motor |
| `coupler_length` | 20 to 250 mm | A-B, carries the foot |
| `rocker_length` | 20 to 250 mm | O4-B |
| `rocker_pivot_x`, `rocker_pivot_y` | inside the box | position of the second pivot O4 on the body, from the hip |
| `foot_x`, `foot_y` | -250 to 250 mm | foot F, a point fixed on the coupler, in the coupler frame (origin A, x axis along A-B) |
| `branch` | 0 or 1 | which of the two ways the loop A-B-O4 closes |
| `crank_start` | -180 to 180 deg | crank angle in the crouched start pose |
| `crank_travel` | -172 to 172 deg | crank rotation during the push (its sign is the direction) |

The single link has 3 variables (`crank_length`, `crank_start`,
`crank_travel`; its tip is the foot). The six-bar has 17: the four-bar's 10
(with the foot replaced by an attachment point on the coupler) plus a shank
hung from that point, a sixth link to a third pivot on the body, and a second
branch; the foot is on the shank. A spring adds 2 (stiffness, wind-up angle).
In the size sweep all length ranges and the box are scaled together.

### 1.3 Outputs

For every case (`results/`):

* the best design found (`designs/<case>.json`) and its jump: height, take-off
  speed, push time, motor work, forces;
* its comparison with the theory bounds of section 2 (share of the ideal);
* the design limits it touches (the *active* limits: what stops it);
* verification: agreement between random seeds, integrator tolerance check,
  energy balance;
* figures, an animation of all jumps, and the computation time
  (`summary.md` has all tables).

From the design tool (Q7, `linkjump/design.py`): for a target jump height,
body mass, leg size and tolerances, the screening of the motor catalog, the
chosen motor, the optimized leg (dimensions, jump, active limits), the
tolerance check (corners and random built legs) and `design.json`,
`leg.png`, `jump.gif`. For a given motor: the instant prediction and the
optimized leg. The surrogate model's validation is in
`results/surrogate/validation.md`.

### 1.4 Model and assumptions

* Planar rigid bodies. The body slides on a vertical rail (no tipping).
* Links are uniform bars with the given mass per length; the body is a point
  mass at the hip.
* The foot is one point on frictionless ground. The ground can push, not pull:
  the robot takes off when the ground force drops to zero or the crank reaches
  the end of its travel. In all optimized designs it is the second: the crank
  hits a mechanical stop while the foot still presses on the ground (10 to
  50 N). The model assumes a rigid stop and that the foot leaves the ground at
  that instant; the impact is not simulated. Because the stop is internal to
  the robot, it does not change the momentum of the centre of mass, which is
  all the jump height depends on.
* If the leg is still pushing after 1 s (a motor far too slow for its
  gearing), there is no take-off: the height is 0 and the design is rejected
  (requirement C8).
* Motor torque = stall torque x (1 - speed / no-load speed), clipped to
  [0, stall torque]: above the no-load speed the motor free-wheels, as with an
  overrunning clutch between motor and crank. With `motor_brakes` the clip is
  [-stall torque, stall torque] instead: a DC motor that stays connected
  brakes as a generator above its no-load speed (used in 6.5 to test this
  assumption). No rotor inertia, no friction.
* Optional torsion spring in parallel with the motor. The motor winds it up
  slowly before the jump and must be able to hold it at every pose (C7).
* **Jump height = rise of the centre of mass after take-off.** The flight is
  ballistic, so it follows from the take-off speed: v^2 / 2g. The rise while
  the foot still pushes is not counted: standing up is not jumping. The
  height of an obstacle the foot could clear also depends on how the leg is
  held in flight (it can be folded); with the leg kept as it is at take-off,
  the foot rises by the same amount.
* Not modelled: collisions between links, joint friction, landing, 3D effects.

### 1.5 Requirements and design limits

Functional

| | Requirement |
|---|---|
| F1 | Simulate one jump of any design of any leg type and report height, take-off speed, forces and energy |
| F2 | Reject infeasible designs and say which limit they break; end cleanly when no feasible design exists |
| F3 | Find the highest-jumping design of each leg type |
| F4 | Find the largest-static-force design and compare its jump with F3 |
| F5 | Compare every design with the theory bounds and report its active limits |
| F6 | Produce comparison figures and an animation |
| F7 | Design tool: from a target jump height, body mass, leg size and tolerances, choose a motor of a catalog, optimize the four-bar and check it against manufacturing errors; if it breaks a rule within the tolerances, design it again (margins, then the next motor) (6.9) |
| F8 | Design tool: predict the optimized jump of a robot without optimizing, with an error measured on robots not used for fitting, and flag optimizations stuck in a local optimum (6.9) |

Performance

| | Requirement | Where it is checked |
|---|---|---|
| P1 | Joints stay closed: constraint error < 1e-9 m | `tests/test_jump.py`, `test_pendulum.py`, `test_fourbar.py` |
| P2 | Energy balance: \|energy change - motor work\| / motor work < 1e-4 | `tests/test_jump.py`, `tests/test_system.py`, `results/summary.md` |
| P3 | Same configuration and seed gives the same design; agreement between seeds is reported | `tests/test_system.py`, `tests/test_optimize.py`, `results/summary.md` |
| P4 | Height changes by < 0.1 % with a 100x tighter integrator tolerance | `tests/test_system.py`, `results/summary.md` |
| P5 | Total computation time is measured and reported | `results/summary.md` |
| P6 | Surrogate prediction: largest error < 5 % on unseen robots inside the fitted ranges, reported outside them; under 1 ms per prediction | `results/surrogate/validation.md`, `tests/test_surrogate.py` |
| P7 | Design tool: the chosen leg meets every design rule at all corners of the tolerance box, or the report says it does not | `tests/test_design_tool.py`, `results/design_example/report.txt` |

Design limits (a design that breaks one is infeasible)

| | Limit | Why |
|---|---|---|
| C0 | crank travel at least 0.3 rad | excludes degenerate designs |
| C1 | the leg can be assembled over the whole stroke | the linkage must not jam |
| C2 | transmission angle between 30 and 150 deg | below 30 deg the joint forces explode and the linkage locks with friction |
| C3 | all joints and the foot stay inside the box | the leg must fit on the robot |
| C4 | sideways foot travel at most 10 % of the body rise | the foot would slip on real ground |
| C5a | the body rises by at least 30 mm over the stroke | a jump needs a push |
| C5b | the leg extends monotonically: leverage at least 5 mm/rad at every pose | it must push all the way, without a dead spot |
| C6 | no joint goes below the ground | |
| C7 | the motor can hold the leg still at every pose and can start the push | it must be able to crouch slowly (and wind up the spring) on its own |
| C8 | the push ends with a take-off within 1 s (checked by the jump simulation) | a leg still pushing after 1 s does not jump |

## 2. Theory: how high could any leg jump with this motor?

A simulated design only means something next to a yardstick.
`linkjump/theory.py` treats the whole robot as a point mass m pushed by a
massless leg, and answers three questions in closed form or with one ODE.
It shares no code with the simulator.

What the yardstick is and is not: it is exact for a point mass, and the
simulated legs are not point masses (their links have mass and rotational
inertia, 4 to 7 % of the robot). So it is a *benchmark* that tells how much is
left to gain, not a proof that no leg can do better; a real leg can exceed it
by a tiny amount (one design reaches 100.006 %, section 9). It also says
nothing about legs outside the topologies that were optimized.

**1. Power limit (any leg, any stroke).** The motor delivers at most
P = Ts w0 / 4 = 10 W, at half its no-load speed. While pushing,
m v dv/dt <= P - m g v, so the body speed stays below

    v_limit = P / (m g) = 0.97 m/s,     jump < v_limit^2 / 2g = 48 mm  (m = 1.05 kg)

No transmission can beat this without storing energy beforehand.

**2. Ideal transmission over a stroke s.** At body speed v the largest force any
leverage can give is P / v (leverage 2 v / w0, motor at half speed). Using it
at every instant gives the highest speed at every height, so

    m v dv/dy = P / v - m g,  v(0) = 0
    =>  y(v) = -v^2 / 2g - a v / g^2 - (a^2 / g^3) ln(1 - g v / a),   a = P / m

gives the best possible take-off speed after a stroke s. The leverage this
needs starts at zero (infinite force at rest) and rises as the body speeds
up: that is the shape a good leg should have (figure `leverage.png`).

**3. Best constant ratio over a stroke s.** A leg with a fixed leverage r (like a
gear and rack) obeys m dv/dt = (Ts / r)(1 - v / (r w0)) - m g; the best r is
found by a 1-D search. This is the simplest alternative a linkage has to beat.

| Stroke | 50 mm | 100 mm | 150 mm | 200 mm | 300 mm | infinite |
|---|---|---|---|---|---|---|
| ideal transmission | 31.5 mm | 39.4 mm | 43.2 mm | 45.2 mm | 47.1 mm | 48.0 mm |
| best constant ratio | 30.1 mm | 38.1 mm | 42.1 mm | 44.5 mm | 46.7 mm | 48.0 mm |

(m = 1.05 kg.) Two things follow before any simulation: a longer stroke helps,
with diminishing returns; and the leverage profile is worth only a few percent
over a well-chosen constant ratio. What the leg design must get right is the
*level* of the leverage (too small and the motor races close to its no-load
speed with little torque left) and a long, straight stroke inside the box.

## 3. Program structure

```
configs/*.json
     |
     v
 study.py ----------------> results/ (designs, summary.json)
     |      summary.py -----> results/summary.md (all tables)
     |      plots.py, animate.py -> results/figures, jump.gif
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
     |          |
     |          v
     +--> theory.py       point-mass yardsticks (independent of the engine)
     +--> robustness.py   manufacturing errors (Monte Carlo, sensitivities, worst case)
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
| `feasibility.py` | Limits C0 to C7, each as a graded violation, and the margin left before each one (active limits). |
| `jump.py` | One jump: stance simulation until take-off, jump height (0 if the leg never takes off). |
| `theory.py` | Point-mass yardsticks: power limit, ideal transmission, best constant ratio (section 2). |
| `robustness.py` | Manufacturing errors: Monte Carlo over built legs, sensitivity of the jump height to each dimension, worst-case tolerance stack-up of every limit (section 6.7). |
| `problem.py` | Design vector to cost: penalties for infeasible designs (including C8, no take-off), objective for feasible ones. |
| `optimize.py` | Differential evolution wrapper, grid search. |
| `study.py` | Run all cases of a configuration (including the size and limit sweeps), compare with the theory, check the motor model and manufacturing errors, save results. Command-line entry point. |
| `summary.py` | Turn a finished study into the Markdown tables of `summary.md` (reads results only; simulates nothing). |
| `plots.py`, `animate.py` | Figures and animation from saved designs. |
| `design.py`, `app.py` | Design tool (section 6.9): from a target jump to a motor, an optimized leg and a tolerance check; or the leg for a given motor. Command line and window. |
| `surrogate.py` | Surrogate model that predicts the optimized jump in a millisecond (physics-based reduced model), with the models it was compared with; fit and validation on unseen robots. Used by the design tool to screen motors and to detect stuck optimizations. |
| `dataset.py` | Optimized four-bars for 40 robots (motor, body mass, leg size): the data of the surrogate model. |
| `scripts/profile_evaluation.py`, `scripts/benchmark.py` | Profiling of one evaluation; integrator comparison and parallel speed-up (section 7). |
| `scripts/check_corner_heights.py` | The jump simulated at all 512 tolerance corners of three designs (section 6.7). |
| `scripts/check_rotor_inertia.py` | The saved designs with an assumed rotor inertia at the crank (section 9). |
| `scripts/make_report_figures.py`, `scripts/make_report_pdf.py` | Figures of `REPORT.md`; `REPORT.md` to `REPORT.pdf`. |

### What the components hand to each other

One design evaluation, from the optimizer's numbers to one cost number. Every
arrow is a plain data object (a dataclass or a dict), so each step can be
tested on its own.

| Step | From -> to | Data | Contents |
|---|---|---|---|
| 1 | `optimize` -> `problem` | `x` (NumPy vector) | one value per free design variable, in the search bounds |
| 2 | `problem` -> `legs` | `values` (dict) | named design variables; integers rounded (assembly branch) |
| 3 | `legs` -> everything else | `Leg` | the `Model` (bodies, joints, forces), start pose `q0`, crank and foot handles, stroke end |
| 4 | `kinematics` -> `feasibility` | `StrokeSweep` | 31 poses over the stroke: coordinates, trunk height, leverage, transmission angles |
| 5 | `feasibility` -> `problem` | `Feasibility` | violation and margin of every limit C0 to C7, holding torque |
| 6 | `dynamics` -> `jump` | `Trajectory` | time, coordinates, velocities, joint forces (multipliers), motor work, end event |
| 7 | `jump` -> `problem` | `JumpResult` | height, take-off speed, push time, end reason, ground force, energy error |
| 8 | `problem` -> `optimize` | `float` | cost: -height if feasible, else a penalty >= 1 (section 1.5) |
| 9 | `study` -> disk | record (dict) | case, best values, metrics, every seed, robustness; `summary.json` holds all records with the configuration, and is all that `summary.py`, `plots.py` and `animate.py` read |

The engine below `legs` sees only bodies, joints and forces; nothing in it
knows what a leg is. That is why the six-bar and the spring needed no change
in the solver.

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
| Point-mass theory as a yardstick | An optimizer always returns *something*; without a bound nobody knows whether it is good. The theory gives what a point mass with an ideal transmission reaches over the same stroke, so the remaining gap can be measured (it is a benchmark, not a strict bound: link inertia can move a real leg slightly past it). |
| Several random seeds per case | Differential evolution is stochastic. If independent runs end at the same height, the result is a real optimum; if not, it is reported as "best found". |
| Re-optimizing with one limit changed | The price of a limit would be its Lagrange multiplier, but the limits are not smooth (minimum over the stroke, integer branches) and differential evolution gives no multipliers. Optimizing again measures the price directly. |
| Monte Carlo for manufacturing errors | At an optimum on its limits, errors act very non-linearly on feasibility (a limit is broken or not). Sampling 200 built legs gives the share that stays within the limits; finite differences give which dimension matters most. 200 samples give the share to about +-3 %. |
| Worst-case stack-up (linearize, then check the corner) in addition | Sampling estimates what is *typical*, not what is *possible*: with 9 independent errors the chance that a random leg is near the worst corner is tiny, so "no violation in 200 samples" proves nothing. Linearizing each margin gives the worst corner in 2n + 1 design checks; checking all 2^n corners (512 for the four-bar, 8 s) confirms the linear choice. |

## 4. How to run

Python 3.10 or newer.

```
pip install -r requirements.txt
```

Run the tests (about 2 minutes; add `-m "not slow"` to skip the long ones).
GitHub Actions runs them on every push, on Linux and Windows, from a clean
install of `requirements.txt` (`.github/workflows/tests.yml`):

```
pytest
```

Try the whole pipeline on a small case (about half a minute):

```
python -m linkjump.study --config configs/quick.json --output results_quick
```

Reproduce the results in `results/` (about 3 hours with 16 processes, section 7):

```
python -m linkjump.study --config configs/default.json
```

Redraw the figures from the saved designs without optimizing again (add
`--refresh` to also recompute the tables with the current analysis code):

```
python -m linkjump.study --figures-only
```

Optimize only some cases of a configuration and merge them into results that
already exist (the time of replaced cases is taken out of the total):

```
python -m linkjump.study --cases fourbar_transmission_35,fourbar_slide_5
```

Profile one design evaluation; compare integrators and measure the parallel
speed-up (section 7); rebuild `REPORT.pdf` from `REPORT.md` (needs Chrome or
Edge and the `markdown` package):

```
python scripts/profile_evaluation.py
python scripts/benchmark.py
python scripts/check_corner_heights.py
python scripts/check_rotor_inertia.py
python scripts/make_report_pdf.py
```

**Design the leg (and choose the motor) for your own robot** (section 6.9).
In a window. Left, the inputs: mode "Target jump" (jump height to reach,
body mass without motor, leg size, tolerances; the motor screening and the
instant estimate update while a slider moves) or mode "Given motor".
"Design the leg" optimizes the leg and checks it against manufacturing errors
(2 to 3 minutes). "Open a design" shows a saved design at once, without
optimizing (the example of section 6.9, the designs of the study, or a saved
`design.json`). Right, the page "Leg & jump" shows the key numbers (motor,
jump, stroke, buildable or not) and plays the jump in slow motion (play,
pause, drag the time slider); "Motor screening" shows the predicted jump of
every catalog motor; "Report" the full text. "Save design..." writes
`design.json`, `leg.png` and `jump.gif`:

![design tool window](app.png)

```
python -m linkjump.app
```

The same from the command line, from a target jump height (motor chosen from
`configs/motors.json`; margins against manufacturing errors unless
`--no-robust`):

```
python -m linkjump.design --target 100 --body-mass 0.85 --size 1.0 --output my_leg
```

or for a given motor (without `--optimize` only the instant prediction):

```
python -m linkjump.design --stall-torque 3 --no-load-speed 15 --mass 1.5 --size 1.2 --optimize --output my_leg
```

Remake the data of the surrogate model (about 2 hours with 16 processes; an
interrupted run continues where it stopped), optimize chosen robots with more
seeds, and fit and validate the models:

```
python -m linkjump.dataset
python -m linkjump.dataset --rerun extrapolation:3,extrapolation:4,train:1 --seeds 2,3
python -m linkjump.surrogate
```

Simulate one design in Python:

```python
from linkjump.legs import build_leg
from linkjump.jump import simulate_jump

leg = build_leg("single_link", {"crank_length": 0.15, "crank_start": -0.35, "crank_travel": -1.05})
jump = simulate_jump(leg)
print(jump.height, jump.takeoff_velocity, jump.end_reason)
```

## 5. Testing and validation

`pytest` runs 175 tests in about 3 to 5 minutes. They are organized in three levels.

### Unit tests: one component, known answer

| File | What is tested | Expected result |
|---|---|---|
| `test_constraints.py` | Jacobian and acceleration term of every joint type | equal to finite differences (1e-7) |
| `test_forces.py` | motor torque at stall, half speed, no-load, overspeed, back-driven | Ts, Ts/2, 0, 0, Ts; peak power Ts w0 / 4 |
| `test_legs.py` | mass, centre of mass, inertia of bar and triangle links | m L^2 / 12; density L^3 / 2 for an equilateral triangle |
| `test_legs.py` | dyad (circle intersection) on a 3-4-5 triangle, unreachable links | (1.8, +-2.4); error with the size of the gap |
| `test_legs.py` | every topology builds a closed mechanism with one degree of freedom | residual < 1e-12, DOF = 1, foot on the ground |
| `test_feasibility.py` | every limit C0 to C7 is triggered by a design made to break it | exactly that limit is reported |
| `test_jump.py` | regression: a motor 20x too slow for the leg is still pushing at the 1 s limit | height 0, design rejected with C8; with more time the same leg does take off |
| `test_feasibility.py` | margins: a limit set exactly to the design's own value | margin 0, reported active, not violated; margin = -violation beyond it |
| `test_theory.py` | ideal-transmission closed form | equal to numerical quadrature (1e-10) and to time integration of F = P / v (1e-8) |
| `test_theory.py` | limiting cases of the theory | short stroke: v = (3 P s / m)^(1/3); long stroke: v -> P / (m g); constant ratio settles at r w0 (1 - m g r / Ts); best ratio -> Ts / (2 m g) |
| `test_legs.py` | size scaling of the search ranges | only lengths and positions are scaled |
| `test_optimize.py` | cost tiers | feasible < 0 < 1 <= limit broken < 10 <= jams < 20 <= cannot be built |
| `test_compiled.py` | vectorized constraint code against the reference code | identical to 1e-13 at random states |
| `test_forces.py` | braking motor above the no-load speed | -Ts/2 at 1.5 w0, -Ts beyond 2 w0; a wheel spun to 3 w0 slows to w0 (free-wheeling: keeps 3 w0) |
| `test_robustness.py` | manufacturing-error analysis | zero tolerance reproduces the design; same seed, same samples; sensitivity predicts a 0.3 mm change to 5 %; exceeded limits in deg, mm, mm/rad, N m (regression: stroke and leverage each in their own unit) |
| `test_robustness.py` | worst-case stack-up | zero tolerance: every corner is the nominal design; small tolerance: the linearly predicted corner is the worst of all 512 corners, its predicted loss within 10 % of the exact one, and no random sample is worse |
| `test_robustness.py` | per-case overrides of limits and parameters | only the named value changes; the box still scales with the size |
| `test_surrogate.py` | robot sampling, surrogate models | every Latin-hypercube stratum used once per input; test robots new, extrapolation robots outside the ranges; physics model with no leg mass and no stroke limit = the point-mass theory, long stroke -> power limit; fit recovers known constants from noise-free data (1e-4); regressions reproduce a power law exactly; cross-validation rejects an over-regularized network |
| `test_design_tool.py` | design tool | inputs reach the optimized problem; screening keeps exactly the motors that pass with the largest error, lightest first; impossible target: no motor, clear message; saved design rebuilt and re-simulated (1e-6); the study's robust four-bar passes the tolerance check at all 512 corners; command line; window (skipped on CI) |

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
| `test_theory.py` | **simulator against the theory** | single link, four-bar, six-bar example legs | take-off speed below the ideal transmission for the same stroke, and below the power limit |
| `test_optimize.py` | optimizer + cost | exhaustive 61 x 61 grid on a two-variable problem | not more than 1 % below the grid optimum (measured: 31.98 mm, grid 31.90 mm) |
| `test_optimize.py` | parallel evaluation | same seed, 1 and 4 processes | identical design |

The comparison with `reference_1dof.py` is the main evidence that the simulator
is right. The simulator describes a four-bar leg with 12 coordinates and 11
constraint equations; the reference describes the same leg with one coordinate
and closed-form geometry, and shares no code with the simulator.

### System tests: the complete program (`test_system.py`)

| Requirement | End-to-end test | Pass criterion |
|---|---|---|
| F1, F5, F6 | run `configs/quick.json` (including a size-sweep case) through the command-line entry point | designs, summary with all tables, seven figures and the animation are written |
| F2 | limits that no design can meet | run ends normally, reports "no feasible design" and the limit |
| F3 | optimized design against the first feasible design of the same run | feasible and not lower |
| F1 | a case with its own limit and a braking motor | both are stored with the design and reproduced when it is simulated again |
| P2 | energy balance of every reported design | error / motor work < 1e-4 |
| P3 | run the same configuration twice, with 4 and with 2 processes | same design, same height |
| P4 | reload a saved design file and simulate it again | same height; < 0.1 % change at another tolerance |
| F7 | design tool with stand-ins for the optimizer and the tolerance check (`test_design_tool.py`) | target reached and not buildable: designed again with margins, then with the next motor; impossible target: clear message |
| F7, P7 | the study's robust four-bar through the tolerance check of the tool | 0 of 512 corners break a rule |
| F8, P6 | surrogate on 16 robots not used for fitting (`python -m linkjump.surrogate`) | 3.6 % largest error inside the ranges (README 6.9) |

F4 (strongest design against highest-jumping design) is demonstrated by the
full study in section 6.

### Bugs found by an external review, and what was done

A program that passes its tests can still be wrong where no test looks. An
independent review of the code (reading it and running it with inputs outside
the study) found three real errors. Each is fixed and has a regression test.
None of them changed an optimized design, which was confirmed by running the
whole study again with the fixed code (section 6.8).

| Finding | Why the tests missed it | Fix | Regression test |
|---|---|---|---|
| A leg still pushing on the ground at the 1 s simulation limit got a jump height from its momentary speed (reproduced: a 7x slower motor gave "1.06 mm" while the foot still pressed with 10 N) | Every tested and optimized leg ends its push long before 1 s | No take-off: height 0, design rejected with the new limit C8 | `test_jump.py` |
| The extension rule had two parts (stroke >= 30 mm, leverage >= 5 mm/rad) but one name, so a leg with 158 mm of stroke and too little leverage was reported as "4.7 mm of stroke short" | The optimizer only uses the sum of the violations, which was right; only the report was wrong | Two limits, C5a stroke and C5b leverage, each in its own unit | `test_robustness.py` |
| "Designed for 35 deg, no built leg goes below 30 deg" was read as a guarantee, but it rested on 200 random samples; a corner of the tolerance box goes down to 28.9 deg | Random samples almost never land on a corner of a 9-dimensional box | Worst-case stack-up added (section 6.7); the claim is corrected | `test_robustness.py` |

## 6. Results

All numbers come from `python -m linkjump.study --config configs/default.json`
(motor: 2 N m stall torque, 20 rad/s no-load speed, so 10 W peak power; trunk
1 kg; links 0.1 kg/m). The first five main cases (single link, four-bar for
jump and for force, six-bar, four-bar with spring) were each optimized five
times with different random seeds, all other cases (spring with braking motor,
margins on every limit, size and limit sweeps) three times; the tables show
the best run. All tables are in `results/summary.md`, the designs in
`results/designs/`.

### 6.1 The jump of every design (Q2)

| Case | Variables | Jump height [mm] | Take-off speed [m/s] | Push time [ms] | Motor work [J] | Static foot force, smallest over the stroke [N] |
|---|---|---|---|---|---|---|
| Single link (no size limit) | 3 | 34.5 | 0.823 | 193 | 1.30 | 17.7 |
| **Four-bar, max jump** | 10 | **43.9** | 0.928 | 214 | 2.12 | 18.7 |
| Four-bar, max static force | 10 | 4.0 | 0.279 | 119 | 0.39 | 102.6 |
| Six-bar, max jump | 17 | 42.7 | 0.915 | 228 | 2.26 | 20.5 |
| Four-bar + spring, max jump | 12 | 377.7 | 2.722 | 25 | 0.002 | 90.2 |

![designs](../results/figures/designs.png)
![comparison](../results/figures/comparison.png)
![animation](../results/jump.gif)

### 6.2 How good are they? Comparison with the benchmark (Q3, Q4)

Each design is compared with the theory of section 2 for its own mass and its
own stroke (the rise of the centre of mass while the foot pushes).

| Case | Stroke [mm] | Jump [mm] | Best constant ratio [mm] | Ideal transmission [mm] | Jump / ideal | Power limit [mm] |
|---|---|---|---|---|---|---|
| Single link | 95.8 | 34.5 | 39.6 | 41.1 | 84.0 % | 51.8 |
| Four-bar, max jump | 162.0 | 43.9 | 43.0 | 44.0 | **99.8 %** | 48.3 |
| Four-bar, max force | 33.8 | 4.0 | 25.5 | 26.8 | 14.8 % | 47.6 |
| Six-bar, max jump | 171.8 | 42.7 | 42.2 | 43.0 | 99.2 % | 46.5 |

![theory](../results/figures/theory.png)
![leverage](../results/figures/leverage.png)

**1. The optimized four-bar and six-bar are within 1 % of the point-mass
benchmark.** A point-mass robot with an ideal transmission cannot do more over
the same stroke, and the two linkages reach 99.8 % and 99.2 % of it. (It is a
benchmark, not a strict bound: link inertia lets a real leg differ from it by
a few hundredths of a percent, section 9.) The
leverage figure shows why: their leverage starts near zero (a large force at
rest), rises steeply, and levels off near 90 mm/rad, the curve that the theory
prescribes (dashed). The optimizer was asked only for jump height; it found
this shape by itself.

**2. The best jumper keeps the motor at its peak-power speed.** A motor with a
linear torque-speed curve delivers its largest power, 10 W, at half the no-load
speed. The four-bar and six-bar reach 10 rad/s within 10 ms and stay there
until the leg is fully extended (figure below). The four-bar motor does 2.12 J
in 214 ms, 99 % of 10 W over that time. Of this, 1.66 J (78 %) lifts the robot
162 mm while the foot is still on the ground and 0.45 J (21 %) is kinetic
energy at take-off; the rest moves the links.

![motor](../results/figures/motor.png)

**3. What is left is the stroke, not the linkage.** The four-bar jumps 43.9 mm
of the 48.3 mm power limit. The missing 9 % is not lost in the linkage
(99.8 %); it comes from the finite stroke: after 162 mm of push even an ideal
transmission reaches only 44.0 mm. A higher jump needs a longer stroke (6.5).

**4. The leverage profile is worth 2 %, the leverage level is what matters.** A
gear and rack with the best constant ratio (85 mm/rad) over the same 162 mm
would jump 43.0 mm, only 2 % below the four-bar. The single link shows the
opposite case: its leverage falls along the stroke (from 113 to 59 mm/rad),
the reverse of the ideal, and it reaches only 84 % of the ideal; even a
constant ratio over its stroke would jump 39.6 mm instead of 34.5 mm.

**5. A six-bar gives no advantage here.** Its stroke is longer (172 mm), but its
leg is heavier (0.067 kg against 0.047 kg), which lowers its power limit to
46.5 mm and its ideal to 43.0 mm. With the four-bar already at 99.8 %, seven
more design variables have nothing left to gain and the extra links only cost
weight.

### 6.3 Is the strongest leg the best jumper? (Q1)

No: it is the worst. The max-force four-bar holds at least 103 N at the foot
over the whole stroke with the motor stalled, 5.5 times more than the max-jump
four-bar (18.7 N), and jumps 4.0 mm, 15 % of the ideal for its stroke.

The reason is its leverage: 7 to 16 mm/rad over the whole stroke (leverage
figure). The body speed is motor speed x leverage, so even at the no-load
speed of 20 rad/s the body cannot move faster than 20 x 0.0153 = 0.31 m/s; the
take-off speed is 0.279 m/s. The motor runs at 18 to 19 rad/s, next to its
no-load speed, and never delivers more than 4 W (motor figure). A large static
force and a high jump need opposite leverages.

![forces](../results/figures/forces.png)

### 6.4 What stops each design from being better

A design limit is *active* when less than 2 % room is left: the optimizer
pushed the design against it. (Margins are on the scale of the violations of
section 1.5; the full list is in `results/summary.md`, section 3.)

| Case | Active limits | Meaning |
|---|---|---|
| Four-bar, max jump | C2 transmission angle, C3 size box, C6 ground | The leg uses the full box from the crouch (a joint just above the ground) to full extension, and is as stretched as the 30 deg transmission angle allows. A longer stroke would break one of these. |
| Six-bar, max jump | C3 size box, C4 foot slide, C6 ground | Same: the stroke is limited by the box and by how straight the foot must move. |
| Four-bar, max force | C2 transmission angle, C4 foot slide | A larger force needs a smaller leverage, which needs the linkage closer to a toggle position; the transmission angle limit stops it. |
| Four-bar + spring | C7 motor holding torque, C4 foot slide, C6 ground | The spring is as strong as the motor can hold (6.5). |
| Single link | C6 ground | Exempt from the box and the foot slide (it cannot meet them). It starts lying flat, with the hip at ground level, to get the longest stroke. |

These limits are design decisions (section 1.2). For example the 30 deg
transmission angle is a common rule of thumb; a designer who accepts 25 deg
gets a 4 mm longer stroke and 0.1 mm more jump (6.6 measures every limit's
price this way).

### 6.5 What would change the answer? A larger leg (Q4) or a spring (Q5)

**A larger or smaller leg.** The four-bar was optimized again with the box and
all length ranges scaled by 0.5 to 1.5:

| Size scale | Box [mm] | Jump [mm] | Stroke [mm] | Ideal for that stroke [mm] | Jump / ideal | Leg mass [kg] | Active limits |
|---|---|---|---|---|---|---|---|
| 0.50 | 75 x 150 | 38.6 | 83.5 | 38.8 | 99.7 % | 0.024 | box, ground |
| 0.75 | 112 x 225 | 42.6 | 128.2 | 42.8 | 99.6 % | 0.035 | box, foot slide, ground |
| 1.00 | 150 x 300 | 43.9 | 162.0 | 44.0 | 99.8 % | 0.047 | transmission angle, box, ground |
| 1.25 | 188 x 375 | 44.0 | 173.5 | 44.1 | 99.7 % | 0.053 | transmission angle, box, foot slide, ground |
| 1.50 | 225 x 450 | 44.0 | 172.6 | 44.2 | 99.6 % | 0.051 | transmission angle, ground |

* At every size the optimizer reaches 99.6 % or more of the ideal: the result
  of 6.2 is not a coincidence of one box size.
* Halving the leg costs 12 % of the jump; a quarter smaller costs 3 %.
* Above the original size the jump stops growing (44.0 mm). The stroke levels
  off at 173 mm and at 1.5x the box is no longer active: the transmission angle
  and the ground limit the stroke instead. And even a much longer stroke would
  add little: the ideal grows only from 44.0 mm to 47.1 mm between 162 mm and
  300 mm of stroke (section 2).
* For this motor and body, the 150 mm x 300 mm box is enough; a larger leg is
  not worth its size.

**A spring.** A torsion spring in parallel with the motor is wound up slowly by
the motor before the jump (limit C7 guarantees that the motor, helped by the
robot's weight, can hold every pose) and released at once. How much it gives
depends on the motor model, so the spring case was optimized twice:

| | Optimized for a free-wheeling motor | Optimized for a braking motor |
|---|---|---|
| Jump with a free-wheeling motor | **377.7 mm** | 313.6 mm |
| Jump with a braking motor | 20.6 mm | **291.6 mm** |
| Push time | 25 ms | 127 ms |
| Highest crank speed | 252 rad/s | 24.8 rad/s |
| Spring energy at the crouch / released | 6.41 J / 4.46 J | 9.04 J / 4.32 J |
| Motor work during the push | 0.002 J | 0.37 J |
| Kinetic energy at take-off | 3.81 J | 2.99 J |
| Active limits | holding torque, foot slide, ground | holding torque, box, ground |

* **A spring multiplies the jump by 6.6 (braking motor) to 8.6 (free-wheeling).** Both designs release about 4.4 J
  in a fraction of a second, an average of 34 to 180 W from a 10 W motor: the
  spring removes the power limit, because the energy is stored beforehand.
* **The free-wheeling design is a catapult.** The spring spins the crank up to
  252 rad/s in 25 ms; the motor gives no torque above 20 rad/s and does almost
  no work (0.002 J). This works only if the motor can free-wheel, for example
  through an overrunning clutch between gearbox and crank.
* **The same design on a DC motor that stays connected jumps 21 mm.** Above its
  no-load speed such a motor brakes as a generator (section 1.4), and at
  252 rad/s it absorbs almost all of the spring's energy. One modelling
  assumption decides between the best and nearly the worst design of the study.
* **Designed for a braking motor, the spring still gives 292 mm.** The
  optimizer then releases the spring slowly (127 ms) through a larger
  leverage, so that the crank stays near the no-load speed (up to 24.8 rad/s,
  braking only in the last 35 ms; figure `motor.png`). This design is also
  safe on a free-wheeling motor (314 mm). The design for the less favourable
  model is the robust choice.
* **What limits it:** the motor's holding torque (C7 active, 1.99 of 2.0 N m in
  both designs). The free-wheeling design also has its wind-up at the upper
  bound of one turn (6.25 of 6.28 rad). The linkage is not what limits it.
* The time to wind up the spring is not counted: at 10 W it takes at least
  0.6 to 0.9 s.

### 6.6 What do the design limits cost? (Q4)

The limits of section 1.5 are design rules, not laws of nature. To see what
each one costs, the four-bar was optimized again with one limit changed (three
seeds each):

![limits](../results/figures/limits.png)

| Changed limit | Jump [mm] | Stroke [mm] | Jump / ideal | Active limits |
|---|---|---|---|---|
| none (transmission >= 30 deg, slide <= 10 %) | 43.9 | 162.0 | 99.8 % | transmission angle, box, ground |
| transmission angle >= 20 deg | 44.1 | 172.0 | 99.2 % | transmission angle, box, ground |
| transmission angle >= 25 deg | 44.0 | 166.4 | 99.7 % | transmission angle, box, ground |
| transmission angle >= 35 deg | 43.7 | 159.1 | 100.0 % | box, ground |
| transmission angle >= 40 deg | 43.5 | 156.1 | 100.0 % | transmission angle, box, ground |
| foot slide <= 5 % | 43.1 | 148.5 | 99.5 % | box, foot slide, ground |
| foot slide <= 20 % | 43.9 | 162.9 | 99.7 % | transmission angle, box, ground |

* **The transmission angle rule is cheap.** From 20 deg to 40 deg the jump
  changes by only 0.6 mm (1.4 %): a stricter rule shortens the stroke a little
  (172 to 156 mm), and section 2 says that a few millimetres of stroke are
  worth little at this length. Every design stays at 99 % or more of its ideal.
* **The foot-slide rule matters only when it is strict.** At 5 % it costs
  0.8 mm (2 %); at 20 % it gains nothing, because the slide is no longer active.
* So the active limits of 6.4 stop the optimizer, but relaxing them would not
  help much. What limits the jump is the motor power and, through the theory
  curve, the stroke.

### 6.7 Manufacturing errors (Q6)

An optimum that touches its limits is exactly on their boundary. What does
that mean for a leg that is built with errors of +-0.5 mm on every length and
+-1 deg on every angle (crank start, crank travel, spring wind-up)? Two
questions, two methods (`linkjump/robustness.py`). Every built leg is checked
against the limits of the stated problem (for the 35 and 40 deg designs and
the design with margins: against the real rules).

**What is typical: Monte Carlo.** 200 copies of each design with uniform,
independent errors, each simulated.

![robustness](../results/figures/robustness.png)

| Design | Jump: mean +- std (nominal) | 5th percentile | Meet every limit | Limits broken (share of legs, worst case) |
|---|---|---|---|---|
| Single link | 34.5 +- 0.1 (34.5) mm | 34.3 mm | 54 % | ground 46 %, 1.9 mm |
| Four-bar, max jump | 43.9 +- 0.1 (43.9) mm | 43.7 mm | 20 % | transmission angle 59 %, 7.0 deg; box 52 %, 0.45 mm; ground 44 %, 10.5 mm; foot slide 22 %, 2.7 mm |
| Six-bar, max jump | 42.7 +- 0.1 (42.7) mm | 42.5 mm | 29 % | box 21 %, 2.8 mm; foot slide 48 %, 6.9 mm; ground 47 %, 6.8 mm |
| Four-bar + spring | 377.8 +- 1.3 (377.7) mm | 375.5 mm | 48 % | foot slide 48 %, 1.2 mm; ground 3 %, 0.2 mm |
| Four-bar + spring, braking motor | 291.4 +- 1.4 (291.6) mm | 289.0 mm | 10 % | transmission angle 58 %, 6.0 deg; ground 46 %, 13.1 mm; holding torque 32 %; foot slide 14 %; box 1 % |
| Four-bar, 35 deg design | 43.7 +- 0.1 (43.7) mm | 43.5 mm | 27 % | box 44 %, 3.7 mm; ground 43 %, 4.9 mm; foot slide 38 %, 3.2 mm |
| Four-bar, 40 deg design | 43.5 +- 0.1 (43.5) mm | 43.3 mm | 42 % | box 40 %, 1.5 mm; ground 45 %, 5.2 mm; leverage 5 %, 0.8 mm/rad; foot slide 2 % |
| **Four-bar, margins on every limit** | 41.5 +- 0.1 (41.5) mm | 41.2 mm | **100 %** | none |

**What is possible: worst-case stack-up.** Random legs almost never combine
all errors in the worst direction: with 9 errors, a sample is within 10 % of
the worst corner in every one of them with a probability of 0.1^9. Each limit
margin is therefore linearized (central differences), every error is set to
the end of its band that lowers it, and that corner is checked; for every
design with at most 10 errors all corners are checked as well (2^9 = 512 for
the four-bars, 1024 with the spring wind-up). Room left before each
rule, nominal -> worst corner (negative: broken):

| Design | Jump, nominal -> worst corner [mm] | Transmission angle [deg] | Leverage [mm/rad] | Ground [mm] | Foot slide [mm] | Box [mm] |
|---|---|---|---|---|---|---|
| Four-bar, max jump | 43.9 -> 43.3 | +0.1 -> -10.8 (336 broken) | +4.9 -> -2.3 (60) | +0.6 -> -17.3 (250) | +1.4 -> -8.0 (230) | +0.05 -> -0.45 (256) |
| Six-bar, max jump (17 errors: linear corner only) | 42.7 -> 40.9 | +5.8 -> -4.9 | +21.0 -> +13.5 | +0.1 -> -19.8 | +0.0 -> -15.9 | +1.2 -> -8.4 |
| Four-bar + spring (1024 corners) | 377.7 -> 372.2 | +35.4 -> +33.0 | +1.0 -> -0.0 (4) | +1.0 -> -1.2 (136) | +0.0 -> -1.5 (508) | +28.0 -> +27.5 |
| Four-bar + spring, braking motor (1024 corners) | 291.6 -> 284.2 | +0.7 -> -12.4 (704) | +88.0 -> +82.8 | +0.2 -> -25.1 (508) | +4.0 -> -16.5 (290) | +0.7 -> -3.1 (126) |
| Four-bar, 35 deg design | 43.7 -> 43.2 | +6.0 -> -1.1 (16) | +10.6 -> +5.0 | +0.4 -> -11.5 (246) | +0.6 -> -3.8 (194) | +0.2 -> -5.7 (239) |
| Four-bar, 40 deg design | 43.5 -> 43.0 | +10.0 -> +5.7 | +2.5 -> -2.6 (140) | +0.3 -> -8.7 (244) | +1.9 -> -1.7 (92) | +0.1 -> -2.8 (264) |
| **Four-bar, margins on every limit** | 41.5 -> 40.8 | +13.7 -> +7.4 | +8.9 -> +3.7 | +19.1 -> +8.8 | +8.8 -> +3.2 | +6.4 -> +5.9 |

The transmission angle column is the room above the 30 deg rule: +0.1 -> -10.8
means 30.1 deg -> 19.2 deg. The motor holding torque (spring designs) is in
`summary.md`, section 7.

* **The jump height is robust.** No built leg jumps more than 1.5 % less than
  its design, and the predicted worst corner costs 1.0 to 1.7 % for the four-bars
  without a spring, 2.5 % for the spring design with a braking motor and 4.2 %
  for the linear worst corner of the six-bar. The optimum is
  flat with respect to the dimensions, as an optimum should be: the most
  sensitive dimension of the four-bar, the crank length, changes the jump by
  0.26 mm per mm (`summary.md`, section 7).
* **What is simulated at the corners.** The design rules are checked at every
  corner, but this check moves the leg quasi-statically through its stroke; the
  jump is simulated only at the corner that the linear estimate predicts to be
  the lowest (the jump column above). `python scripts/check_corner_heights.py`
  simulates the jump at all 512 corners: the lowest is 43.1 mm for the highest
  jumper (the estimate gave 43.3 mm), 40.8 mm for the design with margins and
  117.4 mm for the 100 mm example of 6.9 (both equal to the estimate).
* **The design limits are not.** 80 % of the built optimal four-bars break at
  least one rule; at the worst corner the transmission angle drops from 30 deg
  to 19 deg.
* **No violation in 200 samples is not a guarantee.** None of the 200 legs of
  the 35 deg design went below 30 deg, but 16 of the 512 corners do (worst
  28.9 deg). The linear prediction is a good guide but not exact: for the
  transmission angle it found the worst of all corners for five of the seven
  designs, came within 0.2 deg for the 40 deg design, and missed by almost 6 deg for
  the spring design with a braking motor, whose margins are strongly
  non-linear in the errors. This is why every corner is checked whenever
  there are at most 10 errors (1024 corners).
* **A margin on one limit moves the optimum onto another.** The 40 deg design
  keeps at least 35.7 deg at every corner, but the optimizer used the freedom
  to put it on the leverage rule instead: 140 of its 512 corners break that.
  An optimizer always leans on *some* limit; a margin must be put on all of
  them.
* **A design with margins on every limit passes every check, for 5.5 %.** The
  margins were taken from the worst-case losses of the three four-bars above
  (transmission angle 42 deg instead of 30, box 6 mm smaller on every side,
  foot slide 3 % instead of 10 %, leverage 13 mm/rad instead of 5, joints
  18 mm above the ground). Optimized with them, the four-bar jumps
  41.5 mm (three of three seeds agree) and meets every original rule
  at all 512 corners, with room to spare (the transmission angle stays above
  37 deg). The price is paid in stroke (122 mm instead of 162 mm), not in
  efficiency: the design still reaches 99.7 % of the benchmark for
  its stroke. This is the recommended design.

### 6.8 How far the optimized designs can be trusted

Differential evolution is random. Each case was therefore run with several
seeds; the table gives every run.

| Case | Height of each run | Runs within 1 % of the best | Evaluations | Time [s] |
|---|---|---|---|---|
| Single link | 34.51 / 34.51 / 34.51 / 34.51 / 34.51 mm | 5 of 5 | 38 070 | 206 |
| Four-bar, max jump | 43.82 / 43.85 / 43.82 / 43.90 / 32.95 mm | 4 of 5 | 452 250 | 817 |
| Four-bar, max force | 101.5 / 102.5 / 102.6 / 102.6 / 102.2 N | 4 of 5 | 452 250 | 670 |
| Six-bar, max jump | 36.69 / 42.59 / 42.69 / 42.50 / 41.66 mm | 3 of 5 | 1 533 825 | 2229 |
| Four-bar + spring | 346.8 / 342.3 / 364.0 / 359.4 / 377.7 mm | 1 of 5 | 542 700 | 922 |
| Four-bar + spring, braking motor | 291.6 / 277.7 / 290.2 mm | 2 of 3 | 325 620 | 500 |
| Four-bar, margins on every limit | 41.49 / 41.49 / 41.46 mm | 3 of 3 | 271 350 | 454 |
| Four-bar x0.5 | 37.77 / 38.63 / 38.51 mm | 2 of 3 | 271 350 | 485 |
| Four-bar x0.75 | 42.57 / 42.37 / 42.50 mm | 3 of 3 | 271 350 | 459 |
| Four-bar x1.25 | 44.00 / 43.93 / 44.01 mm | 3 of 3 | 271 350 | 474 |
| Four-bar x1.5 | 43.99 / 44.03 / 44.03 mm | 3 of 3 | 271 350 | 461 |
| Four-bar, six changed limits (6.6) | all within 0.6 % of the best of their case | 3 of 3 each | 6 x 271 350 | 463 to 547 each |

![convergence](../results/figures/convergence.png)

* **Designs without a spring: close to the best for their stroke, by two
  independent arguments.** Most runs end at the same height, and that height
  is within 1 % of the point-mass benchmark for the same stroke. So, as far as
  the benchmark tells, about 0.2 % (four-bar) to 0.8 % (six-bar) is left for
  that stroke. This is strong evidence, not a proof of a global optimum.
* **Single runs do get stuck.** One four-bar run stopped at 33.0 mm and one
  six-bar run at 36.7 mm, in a local optimum. With one seed this would have
  gone unnoticed; with five it is visible and the best run is reported.
* **The spring designs are the best found, not proven optima.** The runs end
  between 342 mm and 378 mm (free-wheeling) and between 278 mm and 292 mm
  (braking). The conclusions do not depend on it: every spring run jumps at
  least 6 times higher than the best design without a spring.
* **The results are reproducible to the last digit.** After the review fixes
  the whole study was run again, and four cases a third time (to measure their
  time on mains power): same seeds, same designs, same heights, bit for bit.
  Against the study before the fixes, 15 of 16 cases were identical; the
  single link came out as its mirror image (crank angles flipped, height equal
  to 1e-8 m), because the fixes changed the penalty of some infeasible
  designs and with it the path of the random search.
* **The simulation itself is not the uncertain part.** For every reported
  design the height changes by at most 1e-5 % with a 100 times tighter
  integrator tolerance, and the energy balance closes to 6e-9 of the motor
  work or better (`summary.md`, section 8).

### 6.9 Designing for another robot: automatic design with a surrogate model (Q7)

Sections 6.1 to 6.8 answer the questions for one robot. A designer has a
different one, and usually asks the question the other way round: *my body
weighs 0.85 kg without the motor, it must jump 100 mm, the leg must fit in
150 x 300 mm and the parts are made to +-0.5 mm: which motor, which leg, and
can it be built?* `linkjump/design.py` answers it in three steps:

    target, body mass, leg size, tolerances
      |
      v
    1. screen     surrogate model: predicted jump with every motor of a catalog   ~10 ms
      |           (its mass added to the body); keep those that reach the target
      |           even if the prediction is off by its largest validated error
      v
    2. design     optimize the four-bar for the lightest motor that passes          2-3 min
      |           (margins on every design rule, 6.7: two seeds; without margins:
      |           rerun with another seed if clearly below the prediction)
      v
    3. check      all 512 corners of the tolerance box + 50 random built legs       ~15 s
      |           against the original design rules; if a rule breaks: back to 2,
      |           with margins if the leg had none, else with the next motor
      v
    motor, link dimensions, jump, active limits, buildable or not

The surrogate model does not replace the simulator or the optimizer; it saves
optimizations. Choosing a motor by optimization would need one optimization
per catalog motor (35 x about a minute); the model needs milliseconds, and
the optimizer then runs once (or twice) for the motor it picked. Its second
use is to catch optimizer failures (below).

**Data.** The motor (stall torque 1-4 N m, no-load speed 10-40 rad/s), the
body mass (0.5-2 kg) and the leg size (0.6-1.4, box and all lengths scaled)
were varied over 40 robots (`linkjump/dataset.py`): 24 for fitting (Latin
hypercube on log scales), 8 other robots in the same ranges for testing, and
8 with one input outside its range for extrapolation. The four-bar of every
robot was optimized with the complete program, two seeds each, the better
one kept (89 optimizations, 1030 s each on one process, 16 at a time: 1 h 50
min). The jumps span 4 to 247 mm.

**One optimization run is not reliable, and the model can tell.** For 8 of
the 40 robots the two seeds ended more than 10 % apart (largest 56 %); 17 of
86 runs stopped more than 3 % below the best run of their robot (figure (c)).
The share of the point-mass benchmark cannot detect them: a stuck run is not
inefficient, it uses a shorter stroke efficiently (95-99.5 % of the benchmark
for its own stroke). A run that ends below the model's prediction by more
than the model's largest test error (3.6 %) flagged 15 of the 17 stuck runs
(5 good runs flagged by mistake; for the training robots this is not an
unseen test). The three robots whose best run was more than 3 % below the
prediction were optimized with two more seeds: one of them really was stuck
(96.5 to 101.2 mm), for the other two all four seeds agreed and the model was
wrong (a 60 rad/s motor and a 0.35 kg body, both outside the ranges). The
design tool uses the same rule to decide whether to rerun an optimization of
a leg without margins. A leg with margins against manufacturing errors is
always optimized with two seeds instead: the model was fitted to legs
without margins, and the price of the margins differs between robots (5.5 %
for the study's robot; in the example below the leg with margins jumped 9 %
less than the screening expected), so its prediction is no reference for
them.

**Models compared** (`linkjump/surrogate.py`, `results/surrogate/validation.md`):

* *Theory only, no data:* the point-mass power limit of section 2.
* *Physics-based reduced model, 3 constants:* the ideal transmission of
  section 2 (exact point-mass optimum for a given stroke) with three facts
  about a real four-bar: the leg has mass (mu per unit size, measured
  directly), its stroke is limited by the box (c_box x size) or by how far a
  crank can turn at the leverage the motor needs at take-off (c_crank x 2
  v_P / w0), whichever is smaller (in the code a smooth minimum,
  s = (s_box^-6 + s_crank^-6)^(-1/6)), and the linkage reaches a share eta of the
  ideal. c_box, c_crank and eta are fitted by least squares on log(height).
  The same model *calibrated on the study's one robot* (its leg mass, stroke
  and share of the benchmark) shows what the data add.
* *Data-driven, no physics:* power law (5 coefficients), quadratic in the log
  inputs (15), and a small neural network (scikit-learn MLP, size and
  regularization chosen by 6-fold cross-validation on the training robots
  only, average of 5 networks).

| Model | Test robots: mean / max error | Outside the ranges: mean / max | Fit time |
|---|---|---|---|
| Theory only: power limit (no data) | 62.8 % / 203 % | 81.5 % / 210 % | - |
| Physics model, calibrated on the study's one robot | 2.7 % / 6.1 % | 5.3 % / 18.6 % | - |
| **Physics model, 3 constants fitted to 24 robots** | **1.7 % / 3.6 %** | **3.2 % / 11.6 %** | 0.2 s |
| Power law, 5 coefficients | 13.7 % / 31.8 % | 19.9 % / 30.3 % | < 1 ms |
| Quadratic in log inputs, 15 coefficients | 1.6 % / 3.1 % | 2.9 % / 6.9 % | < 1 ms |
| Neural network (8 tanh neurons, 5 networks) | 1.2 % / 2.6 % | 3.5 % / 9.1 % | 6 s |

One optimization: about 1000 s of process time (about 1 min with 16 processes); one prediction: under 1 ms.

![surrogate model](../results/figures/surrogate.png)

* **Theory alone is not a predictor.** The power limit ignores the stroke and
  overestimates by up to a factor of 3 for strong motors, whose jump the box
  limits. The 43.3 mm the physics model gives for the study's robot needs the
  stroke, the leg mass and the share of the ideal, i.e. at least one
  optimized design.
* **One optimized robot already gives a useful model (2.7 % mean error); the
  data make its error known and smaller in the worst case** (6.1 to 3.6 %
  inside the ranges, 18.6 to 11.6 % outside). The known largest error is
  what the tool uses as its safety margin when it screens motors and when it
  decides that an optimization run is stuck.
* **The fitted constants are physical:** 42 g of leg per unit size (the
  study's four-bar: 47 g), 147 mm of stroke per unit size in a 300 mm tall box
  (study: 162 mm), 1.67 rad (96 deg) of effective crank travel, eta = 1.01
  (the four-bars reach the ideal transmission for their stroke, as in 6.2).
  The model predicts the jump better than the stroke (17 % mean error on the
  stroke): near the power limit the jump depends little on the stroke.
* **Inside the ranges the data-driven models are as accurate** (quadratic
  1.6 %, network 1.2 % mean), and the quadratic extrapolates best in the worst
  case. The physics model is used in the tool because it is as accurate with
  3 constants instead of 15, stays below the motor's power limit by
  construction, and also predicts the stroke and the leverage the leg needs;
  its largest error (11.6 %, a 60 rad/s motor) is known and used as margin.
  The network adds nothing here: 24 points and 4 inputs are too few for it to
  beat a quadratic, and it takes 6 s instead of 1 ms to fit.

**Example** (`results/design_example/`):

```
python -m linkjump.design --target 100 --body-mass 0.85 --size 1.0 --output results/design_example
```

Output (`results/design_example/report.txt`, shortened):

```
1. Screening with the surrogate: 35 motors in 13 ms
   motor       motor mass  robot mass  predicted jump  lowest (largest error)  passes
   30W-30         0.40 kg     1.25 kg       133.0 mm           128.2 mm         yes
   30W-40         0.40 kg     1.25 kg       131.8 mm           127.0 mm         yes
   30W-10         0.40 kg     1.25 kg       133.3 mm           117.9 mm         yes
   ...           (all 5 W to 20 W motors predicted below 100 mm)
2. Optimization of the leg:
   motor 30W-30: optimized jump 120.5 mm (predicted 133.0 mm), 2 runs, 133 s
     seed 0: 120.5 mm
     seed 1: 118.7 mm
3. Result: motor 30W-30 (4 N m, 30 rad/s, 0.403 kg), jump 120.5 mm (with margins on every design rule)
   stroke 114 mm, 98.7 % of the point-mass benchmark for this stroke;
   limits it rests on: C3_box, C4_foot_slide, C6_ground
   crank 68.8 mm, coupler 71.9 mm, rocker 118.4 mm, rocker pivot (-64.1, -71.2) mm, ...
4. Manufacturing errors (+-0.5 mm, +-1 deg), judged by the original design rules:
  corners of the tolerance box breaking a rule  0 of 512
  random built legs within the rules            50 of 50
  jump of the built legs                        119.0 mm lowest, 120.4 mm mean
  => buildable: every corner meets every rule
```

![example leg](../results/design_example/leg.png)

The 20 W motors (0.28 kg) were predicted at 89 to 94 mm with margins, below
the target; the 30 W motor reaches 120.5 mm with a leg that can be built. A third seed tried in an earlier run of the same example stopped at
58 mm: one seed would not have been enough.

The same in the window (`python -m linkjump.app`, tab "Target jump"): the
screening table and chart update while the inputs move; "Design" runs steps
2 and 3 in the background.

**Limits of the design tool.** The motor catalog (`configs/motors.json`) is
an example built from a scaling rule, not real products; real data sheets
should replace it. Only the four-bar is designed (it was the best leg in
6.1-6.5). The margins of the robust design were derived for the study's
robot and are scaled with the leg size; the tolerance check then verifies
them for each new design. The screening assumes that the margins cost 5.5 %
of the jump, as for the study's robot; in the example the leg jumped 9 % less
than that (120.5 instead of 133.0 mm), so the screening can be optimistic for
robust designs (the target was still met;
if it is not, the tool falls back to the next motor). Motors with a stall
torque above 4 N m lie outside the data of the model; the larger
extrapolation error is then used as margin.

## 7. Computation time and profiling

Measured on a laptop with an Intel Core Ultra 5 125H (4 performance cores with
two threads each, 8 efficiency cores, 2 low-power cores: 18 threads), on mains
power, Python 3.12, 16 worker processes.

| | |
|---|---|
| Total time of the full study (17 cases) | 10 679 s (2 h 58 min) |
| Design evaluations | 6 329 565 |
| Throughput | 593 evaluations per second |
| Worker time per evaluation | 27 ms (16 x 10 679 s / 6 329 565) |
| Manufacturing errors (8 designs: 200 legs each, plus up to 1024 corners) | 125 s |
| Test suite | 175 tests, about 3 to 5 minutes |

| Part of the study | Time [s] | Share |
|---|---|---|
| Limit sweep (6 limits x 3 seeds) | 2996 | 28 % |
| Six-bar (17 variables, population 255, 5 seeds) | 2229 | 21 % |
| Size sweep (4 sizes x 3 seeds) | 1879 | 18 % |
| Four-bar, max jump and max force | 1487 | 14 % |
| Four-bar + spring, both motor models | 1422 | 13 % |
| Four-bar, margins on every limit | 454 | 4 % |
| Single link | 206 | 2 % |

The six-bar needs a larger population (15 per variable) and more generations;
the several seeds multiply every case by three or five. Both are what makes the
results trustworthy (6.8), so the time was spent on purpose. Cases can be
added or repeated with `--cases`, without repeating the others.

The times are from runs on mains power with no other job on the computer.
A first run of the final code was disturbed: the computer went to sleep
during one case (39 138 s for a 15-minute job) and three cases ran on battery
with a throttled CPU. Those four cases were run again with `--cases`, which
replaces their times in the total; their designs came out bit for bit the
same.

The design tool (6.9) has its own costs:

| | |
|---|---|
| Data of the surrogate model: 89 optimizations of 40 robots (lighter optimizer: population 10 per variable, 350 generations) | 1 h 51 min with 16 processes, one optimization per process (1030 s each) |
| Fitting the physics model / the neural network (with cross-validation) | 0.2 s / 6 s |
| One prediction | under 1 ms; screening 35 motors: 13 ms |
| One optimization of a leg in the tool (14 processes) | about 1 minute per seed |
| Tolerance check of a leg (512 corners + 50 built legs) | about 15 s |

For the data, many one-process optimizations side by side were preferred to
one 16-process optimization at a time: they do not wait for the slowest design
of each generation (benchmark below).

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

Without this change the full study would take about 8 hours instead of 3.
After the change the time is spread over `accelerations` (assembling and
solving the linear system), the vectorized constraint code and the
least-squares solves of the stroke sweep; no single function dominates. The
number of right-hand-side evaluations (341 for the four-bar jump) is already
small because of the 8th-order integrator, so further gains would have to come
from the per-call overhead of NumPy on these small matrices (12 to 21
unknowns), for example with compiled code. That was not needed.

### Two choices checked by measurement (`scripts/benchmark.py`)

`python scripts/benchmark.py` (about 10 minutes) measures both; full tables in
`results/benchmark.md`.

![benchmark](../results/figures/benchmark.png)

**Which integrator?** The optimized four-bar jump with four `solve_ivp`
methods at rtol 1e-4 to 1e-10, error of the height against DOP853 at 1e-13
(left figure). For the accuracy the study uses (about 1e-10):

| Method | rtol needed | Right-hand sides | Time [ms] | vs DOP853 |
|---|---|---|---|---|
| **DOP853** (8th-order Runge-Kutta, used) | 1e-8 | 596 | 43 | 1.0x |
| LSODA (switches between Adams and BDF) | 1e-10 | 613 | 60 | 1.4x |
| RK45 (5th-order Runge-Kutta) | 1e-9 | 1010 | 77 | 1.8x |
| Radau (implicit, for stiff problems) | 1e-8 | 2537 | 257 | 6.0x |

* A high-order explicit method wins because the motion is smooth and not
  stiff: the fastest time scale (Baumgarte 1/20 s, motor) is long compared
  with the step. The implicit Radau pays for Jacobians and linear solves it
  does not need. At low accuracy (1e-6) RK45 is as fast as DOP853.
* **Judgment:** rtol 1e-8 is more than the optimization needs (the error is
  8e-11, while seeds differ by 1e-3). rtol 1e-6 (error 3e-8) would make the
  jump simulation 30 % faster, about 20 % of a whole evaluation. It was kept
  because the validation tests check the energy balance and the take-off time
  far below 1e-6, and the saved results would change in their last digits.

**Do 16 processes give 16 times the speed?** No. Measured with 1 to 16
worker processes, (a) on a fixed batch of 640 feasible designs, each timed
inside its worker, and (b) on a 30-generation run of differential evolution
as in the study (right figure):

| Workers | Batch: speed-up | Batch: time per evaluation | Batch: workers busy | Differential evolution: speed-up |
|---|---|---|---|---|
| 1 | 1.0 | 49 ms | 100 % | 1.0 |
| 2 | 1.9 | 51 ms | 100 % | 1.7 |
| 4 | 3.1 | 63 ms | 99 % | 2.7 |
| 8 | 4.7 | 82 ms | 99 % | 3.8 |
| 16 | 5.7 | 129 ms | 93 % | 4.3 |

* **The program is not the limit, the processor is.** With 16 processes the
  workers are busy 93 % of the time, but every evaluation takes 2.6 times
  longer: the extra processes run on efficiency cores and on the second
  thread of a performance core, and all cores share one power budget, so the
  clock drops as more of them work. 16 x (49 / 129) x 0.93 = 5.7.
* **Differential evolution loses a little more** (4.3 instead of 5.7): every
  generation of 150 designs waits for its slowest evaluation, and evaluations
  differ by a factor of 50 (an infeasible design is rejected in a few
  milliseconds, a feasible one is simulated).
* **Every worker count gives the same design**, bit for bit
  (`updating="deferred"`), so the number of processes changes only the time.
* **Judgment:** beyond 8 processes little is gained (3.8 -> 4.3). Running the
  seeds of a case at the same time (say 5 seeds x 3 processes) instead of one
  after another would avoid part of the waiting; this would change only the
  time, not the results, and was not done. Repeated measurements differ by
  about 10 % (temperature, background load).

## 8. Differences from the proposal

| Proposal | Final program | Reason |
|---|---|---|
| Four-bar leg only, equations of motion derived for one coordinate | Single link, four-bar, six-bar, optional spring, on a general planar simulator | The question was widened from "which four-bar" to "which mechanism". The one-coordinate model was kept as the independent reference in the tests. |
| Jump height = rise of the centre of mass from the crouch to the apex | Rise after take-off only | With the first definition the optimizer found legs that only stand up slowly (207 mm "jump" with 181 mm of it on the ground). |
| Max-force design = largest static force in the start pose | Largest value of the smallest static force over the stroke | The start-pose force has no maximum; it grows without bound near a toggle position. |
| C7: motor can hold the start pose | Motor can hold every pose of the stroke | Needed so that the motor can wind up the spring by itself. |
| All designs obey the size box | The single link is exempt from the box and foot-slide limits | A single bar cannot satisfy them at all; it is kept as a reference only. |
| Report the best design found | Compare every design with a point-mass theory bound and list its active limits | Without a yardstick a number like 43.9 mm cannot be judged. The benchmark shows about how much is left (0.2 %) and the active limits show what stops the design. |
| (not in the proposal) | Five random seeds per main case, agreement between them reported | A single random run can stop in a local optimum (it happened, 6.8). |
| (not in the proposal) | Size sweep, box and length ranges scaled together | Answers whether a larger leg is worth it (6.5). |
| (not in the proposal) | Limit sweep, motor-model check, manufacturing errors | An optimum is only as good as its assumptions. These three checks found that the transmission rule is cheap, that the spring result depends on the motor model (378 mm vs 21 mm), and that built legs break the rules unless the design keeps a margin. |
| (not in the proposal) | Worst-case tolerance stack-up and a design with margins on every limit | An external review showed that 200 random samples had been read as a guarantee. The worst case is now checked at all 512 corners, and a design that passes all of them is part of the study. |
| Research question "which linkage jumps highest" | "How much mechanism complexity is worth it", in six questions | The results answered a larger question than the one asked: the linkage reaches 99.8 % of the benchmark, so the interesting result is where design effort still pays off. |

## 9. Limitations

* The trunk is on a vertical rail and the foot is frictionless, so balance and
  foot slip are not part of the problem.
* The motor has no rotor inertia and no gearbox losses. With a real geared
  motor the reflected rotor inertia (gear ratio squared times rotor inertia)
  matters in a 0.2 s push. `python scripts/check_rotor_inertia.py` adds an
  assumed inertia to the crank of the saved designs and simulates them again,
  without optimizing again:

  | Jump [mm] with a reflected inertia of | 0 | 0.001 | 0.003 | 0.01 kg m^2 |
  |---|---|---|---|---|
  | Single link | 34.5 | 29.4 | 23.2 | 14.1 |
  | Four-bar | 43.9 | 44.7 | 45.5 | 43.4 |
  | Six-bar | 42.7 | 42.5 | 41.7 | 37.4 |
  | Four-bar, margins on every limit | 41.5 | 41.1 | 39.9 | 34.3 |
  | 100 mm example (6.9) | 120.5 | 117.6 | 111.2 | 90.7 |
  | Four-bar + spring, braking motor | 291.6 | 278.4 | 254.9 | 196.0 |
  | Four-bar + spring, free-wheeling motor | 377.7 | 99.5 | 41.8 | 11.9 |

  With 0.01 kg m^2 the 100 mm example misses its target, and the free-wheeling
  spring design works only if a clutch disconnects the rotor. For a real motor
  its inertia has to be in the model before the leg is designed.
* Two motor models were compared above the no-load speed (free-wheeling and
  braking, 6.5). A real drive lies between them and depends on the motor
  driver; it matters only for spring designs.
* The theory bound treats the robot as a point mass with a massless leg, so it
  is not strict to the last hundredths of a percent. The four-bar designed for
  35 deg reaches 100.006 % of it: its links hold up to 0.011 J of kinetic
  energy in the middle of the push and give 0.003 J of it back to the body
  before take-off, which a point mass cannot do.
* Links are bars with a fixed mass per length; strength and joint loads are
  not checked (the 247 N peak ground force of the max-force design and the
  625 N of the spring design are not compared with any allowable load).
* Only one type of six-bar (Stephenson type, a shank hung from the coupler) was
  studied. Other six-bars could differ, but none is expected to exceed the 46 to 48 mm
  power limit.
* The spring design depends on the allowed wind-up (one turn) and the motor's
  holding torque; the time and energy to wind it up are not counted.
* The spring optimizations do not converge to a single design (6.8).
* The push ends at a rigid crank stop and the foot is assumed to leave the
  ground at that instant (section 1.4); the impact is not simulated. The jump
  height is the rise of the centre of mass, not the clearance of the foot.
* The margins of the robust design (6.7) were chosen once from the worst-case
  losses of other designs and then verified; they are sufficient, not the
  smallest possible, so 5.5 % is an upper estimate of the price.
* Manufacturing errors are independent and uniform; real errors can be
  correlated (one cutting tool for all links). The spring stiffness was not
  varied.
* The worst-case check tests the corners of the tolerance box. A margin that
  is not monotonic in an error could be smallest inside the box; for the
  robust design the 200 random samples (inside the box) and the 512 corners
  all pass with room to spare, but this is a check, not a proof.
* The design tool (6.9) designs only four-bars, and its motor catalog is an
  example built from a scaling rule, not real products. Its surrogate model
  was fitted to 24 robots (and tested on 16 more) optimized with a lighter optimizer than the study
  (two seeds each); a stuck optimization in the data makes a reference value
  too low (the three suspicious robots were rerun, the others were not). The
  model predicts the stroke much less accurately (17 %) than the jump.

## 10. Conclusions

1. **Is the strongest leg the best jumper? (Q1)** No. It jumps 4 mm, because a
   large static force needs a small leverage, and a small leverage makes the
   motor spin at its no-load speed.
2. **Which mechanism jumps highest? (Q2)** Without a spring, the four-bar
   (43.9 mm). The six-bar (42.7 mm) is not better and the single link
   (34.5 mm) is clearly worse.
3. **How good is it? (Q3)** 99.8 % of a point-mass benchmark for its stroke
   and 91 % of the motor's power limit. It keeps the motor at its peak-power
   speed for the whole push, with a leverage curve that follows the
   theoretical ideal. Four of five independent optimizer runs agree within 1 %.
4. **Does more complexity help? (Q4)** No: not more links, not a larger leg
   (above the original box the jump stays at 44 mm), and hardly looser rules
   (20 to 40 deg transmission angle: 44.1 to 43.5 mm). A gear with the best
   constant ratio is within 2 %. For a power-limited motor, the leverage
   *level* matters and its profile only a little.
5. **What has to change instead? (Q5)** The physical principle: a spring stores
   energy before the jump and multiplies the height by 6.6 to 8.6 (292 to
   378 mm). Then the motor's holding torque sets the height, and the design
   must be made for the motor as it is really connected.
6. **Does the optimum survive manufacturing? (Q6)** Its height does (less than
   1.5 % lost), its design rules do not (80 % of built legs break one). A
   random sample cannot prove a margin; a worst-case check can. With margins
   on every limit the four-bar jumps 41.5 mm and meets every rule at every corner
   of the tolerance box.
7. **Can the program design for another robot? (Q7)** Yes: from a target
   jump, a body mass and a leg size it chooses the lightest catalog motor,
   optimizes and checks the leg in a few minutes. A physics-based model with 3
   constants, fitted to 24 optimized robots, predicts the optimized jump of
   unseen robots within 3.6 % (11.6 % outside the fitted ranges), where theory
   alone is off by up to a factor of 3. It saves one optimization per
   candidate motor, and it catches optimizations stuck in a local optimum,
   which happened in 17 of 86 single runs.

So, how much mechanism complexity is worth it? For this motor, a four-bar
and no more: beyond it, the effort is better spent on energy storage and on
making the design robust.

For a designer of such a robot:

* choose the leverage level so that the motor runs at half its no-load speed,
  and make the stroke as long as the space allows (the linkage shape then
  follows: for this kind of motor and space a four-bar was enough);
* check margins with a worst-case analysis, not only with random samples, and
  put a margin on every active limit, because the optimizer leans on whichever
  limit is left without one;
* add a spring if a high jump matters more than how often the robot can jump,
  and optimize it for the motor as it will really be connected (with or
  without an overrunning clutch).
