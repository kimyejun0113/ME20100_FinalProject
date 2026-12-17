# How much mechanism complexity is worth it?

**Design optimization and performance limits of a motor-driven jumping leg**

ME20100 Final Project, short report. The full documentation (every table, figure and
test) is `README.md`; the code is in `linkjump/`, the tests in `tests/`;
`docs/QA.md` explains the methods question by question.

## 1. Problem

A 1 kg one-legged robot has one small geared motor (stall torque 2 N m, no-load
speed 20 rad/s, so 10 W peak power) and must jump as high as possible. A leg
linkage turns the motor's rotation into extension of the leg. Its *leverage*
r = d(height)/d(crank angle) decides how torque and speed reach the body
(force = torque / r, body speed = motor speed x r), and the link dimensions
decide how r changes along the stroke.

The intuitive answer is "make the leg strong" and "a more complex linkage can
do more". The project tests both with a chain of six questions:

| | Question | Section |
|---|---|---|
| Q1 | Is the strongest leg the best jumper? | 5.1 |
| Q2 | Which mechanism jumps highest: single link, four-bar or six-bar? | 5.2 |
| Q3 | How good is the best design, and how do we know? | 5.2 |
| Q4 | Do more links, a larger leg or looser design rules help? | 5.3 |
| Q5 | If the linkage is at its limit, what has to change instead? | 5.4 |
| Q6 | Does the optimum survive manufacturing errors? | 5.5 |

**Inputs** (`configs/default.json`): motor, body mass, link mass per length,
the space the leg may use (150 x 300 mm box), and design rules: transmission
angle >= 30 deg, sideways foot slide <= 10 % of the rise, stroke >= 30 mm,
monotonic extension, no joint below the ground, the motor can hold every pose,
take-off within 1 s (C0 to C8). **Design variables**: link lengths, pivot
positions, foot position, crank start angle and travel, assembly branch
(3 for the single link, 10 for the four-bar, 17 for the six-bar, +2 for a
spring). **Outputs**: the best design of each case, its jump, its gap to a
theoretical benchmark, the limits that stop it, its sensitivity to
manufacturing errors, figures and computation time.

**Main assumptions**: planar rigid links with mass; body on a vertical rail;
frictionless point foot; linear torque-speed motor without rotor inertia; the
push ends at a rigid crank stop and the foot leaves the ground at that instant;
jump height = rise of the centre of mass after take-off (v^2 / 2g).

**Requirements**: joints closed to 1e-9 m; energy balance error < 1e-4 of the
motor work; height unchanged (< 0.1 %) with a 100x tighter integrator
tolerance; same seed gives the same design; computation time reported.

## 2. Computational approach

| Part | Method | Why |
|---|---|---|
| Dynamics | Body coordinates (x, y, angle per link) + constraint equations, Lagrange multipliers, Baumgarte stabilization | One solver for every topology; the multipliers are the joint forces, so the ground force that decides take-off comes for free |
| Integration | DOP853 (8th-order adaptive Runge-Kutta) with events for take-off, stroke end and collapse; motor work as an extra state | Smooth, short motion: high order reaches 1e-8 in a few hundred steps; exact energy bookkeeping |
| Feasibility | Quasi-static sweep of the stroke (Newton assembly); each limit as a graded violation and a margin | The optimizer needs a slope from infeasible to feasible; margins show which limits are *active* |
| Optimization | Differential evolution, parallel, 3 to 5 random seeds per case, penalty in three tiers | Cost is discontinuous, has integer variables and no gradient; seeds expose local optima |
| Benchmark | Point-mass theory (`theory.py`, no shared code): power limit P/(mg), ideal transmission (closed form), best constant ratio | An optimizer always returns *something*; the benchmark says how much is left |
| Robustness | Monte Carlo (200 built legs), central-difference sensitivities, worst-case tolerance stack-up (linearized corner + all 2^n corners) | Sampling shows what is typical, the stack-up what is possible |

## 3. Implementation

About 3 400 lines of Python in 20 modules, in two layers. The engine
(`model`, `constraints`, `compiled`, `forces`, `assembly`, `dynamics`) knows
nothing about legs. The leg layer (`legs`, `kinematics`, `feasibility`,
`jump`, `problem`, `optimize`, `theory`, `robustness`, `study`) builds a model
from a design vector, checks it, simulates the jump and turns it into one cost
number. `study.py` runs every case of a configuration file and writes
`results/` (designs, `summary.json`, `summary.md`, figures, animation). Adding
a mechanism means writing one builder function; the solver does not change.

## 4. Testing and validation

`pytest` runs 149 tests (about 2 minutes) on three levels.

* **Unit** (one component, known answer): joint Jacobians against finite
  differences, motor curve, link mass properties, every design limit triggered
  by a design built to break it, the theory against quadrature and its
  limiting cases.
* **Integration**: pendulum period against the elliptic integral (error
  < 1e-11); four-bar position against the closed form (< 1e-10 m); energy
  conservation (drift 4e-9); contact release time (< 1e-9). The key test
  compares the whole simulator (four-bar: 12 coordinates, 11 constraints)
  with an **independently derived one-coordinate Lagrange model** (agreement
  better than 3e-7 in height, take-off speed and stance time). The optimizer
  is checked against an exhaustive 61 x 61 grid.
* **System**: the complete pipeline on a small configuration; saved designs
  re-simulated from their files; same seed, same result; 100x tighter
  tolerance changes the height by < 1e-5 %. GitHub Actions runs all tests on
  Linux and Windows from a clean install of the pinned `requirements.txt`.

**Validation of the results**: every design is compared with the point-mass
benchmark; seeds are compared with each other; the final code gives the same
designs bit for bit when run again (four cases were rerun to time them on mains
power). Against the study before the review fixes, 15 of 16 cases were
identical and the single link came out as its mirror image with the same
height.

**Review.** An external review of the code found three real bugs, which are
fixed and covered by regression tests: (1) a leg still pushing at the 1 s time
limit was given a jump height (now height 0 and rejected, C8); (2) a
too-small leverage was reported as "stroke too short" in mm (the two parts of
the extension rule are now separate limits with their own units); (3) the
claim that a 35 deg design "guarantees" 30 deg after manufacturing rested on
200 random samples; the worst-case analysis found 16 of 512 tolerance corners
below 30 deg (worst 28.9 deg). None of them changed an optimized design.

## 5. Results

| Design | Jump [mm] | Share of the point-mass benchmark |
|---|---|---|
| Best constant ratio (gear and rack, theory, 162 mm stroke) | 43.0 | 97.7 % |
| Single link | 34.5 | 84.0 % |
| **Four-bar** | **43.9** | **99.8 %** |
| Six-bar | 42.7 | 99.2 % |
| Four-bar, max static force | 4.0 | 14.8 % |
| Four-bar + spring, braking motor | 291.6 | (spring) |
| Four-bar + spring, free-wheeling motor | 377.7 | (spring) |
| Four-bar with margins on every limit (buildable) | 41.5 | 99.7 % (122 mm stroke) |

**5.1 The strongest leg is the worst jumper (Q1).** The max-force four-bar holds
103 N at the foot, 5.5 times more than the max-jump four-bar, and jumps 4 mm.
Its small leverage makes the motor race at its no-load speed, where it has no
torque left; the best jumper instead keeps the motor at half its no-load speed,
where it delivers its full 10 W, for the whole 214 ms push.

**5.2 A four-bar is enough (Q2, Q3).** It reaches 99.8 % of the point-mass
benchmark for its stroke; the optimizer found the ideal leverage curve
(rising from near zero) on its own. Four of five seeds agree within 1 %. The
remaining gap to the motor's power limit (48 mm) is the finite stroke, not the
linkage.

![Designs against the point-mass benchmark](results/figures/theory.png)

**5.3 More complexity does not pay (Q4).** The six-bar (7 more variables) jumps
less: there is nothing left to gain and its links are heavier. A 1.5x larger
leg gains 0.1 mm. Changing the transmission rule from 20 to 40 deg changes
the jump by 1.4 %. Even a well-chosen *constant* ratio is only 2 % below the
four-bar: the leverage *level* matters, its profile hardly.

**5.4 Energy storage does (Q5).** A torsion spring wound up slowly by the motor
removes the power limit: 7 to 9 times higher jumps. But the result depends on
one modelling assumption: the best design for a motor that free-wheels above
its no-load speed (378 mm) jumps 21 mm on a DC motor that brakes there. A
design made for the braking motor (292 mm) works on both.

**5.5 Manufacturing (Q6).** With +-0.5 mm and +-1 deg errors the jump changes by
less than 1.5 %, but an optimum sits on its limits: 80 % of built optimal
four-bars break a rule, and the worst corner of the tolerance box lowers the
transmission angle by up to 11 deg. A margin on one rule moves the optimum onto
another (the 40 deg design keeps 35.7 deg at every corner but loses its
leverage margin instead). So the margins were put on *every* active limit
(transmission angle 42 deg, box 6 mm smaller on each side, foot slide 3 %,
leverage 13 mm/rad, joints 18 mm above the ground). Optimized with them, the
four-bar jumps 41.5 mm (all three seeds agree), 5.5 % less than the optimum,
and meets every original rule at all 512 corners of the tolerance box and in
all 200 random samples. The price is stroke (122 instead of 162 mm), not
efficiency: it still reaches 99.7 % of the benchmark for its stroke.

![Manufacturing errors](results/figures/robustness.png)

## 6. Computation time and profiling

The full study (17 cases, 6.3 million design evaluations) takes 10 679 s
(2 h 58 min) on 16 worker processes (18-thread PC), 27 ms of worker time per
evaluation; the manufacturing-error analysis takes 125 s. The six-bar (21 %)
and the two sweeps (46 %) cost the most; several seeds per case multiply
everything by three or five, on purpose (they exposed the stuck runs).
`cProfile` showed that more than half of an evaluation went into per-joint
small-matrix code (about 40 `rotation` calls per right-hand side). Evaluating
all joints with array operations (`compiled.py`, checked against the original
to 1e-13) made an evaluation 2.8x (four-bar) to 3.6x (six-bar) faster.

Two choices were checked by measurement (`scripts/benchmark.py`). **Integrator:**
at the accuracy used (height error about 1e-10), DOP853 needs 43 ms per jump,
LSODA 1.4x, RK45 1.8x and the implicit Radau 6x as long: the motion is smooth
and not stiff, so high-order explicit steps win. rtol 1e-8 is more than the
optimizer needs; 1e-6 would have saved about 20 % of an evaluation.
**Parallelism:** 16 processes are not 16 times faster. On a fixed batch of
designs the speed-up is 5.7: the workers are busy 93 % of the time, but each
evaluation takes 2.6x longer, because the extra processes run on efficiency
cores and hyper-threads and share one power budget. Differential evolution
reaches 4.3, since each generation waits for its slowest evaluation. Every
worker count gives the same design. Beyond 8 processes little is gained
(figure and tables: README section 7).

## 7. Conclusions and limitations

With a power-limited motor, mechanism complexity is worth little beyond a
four-bar: it already reaches 99.8 % of a point-mass benchmark, and a constant
gear ratio is within 2 %. What the design must get right is the leverage level
(motor at half its no-load speed) and a long stroke. Real gains come from a
different physical principle, energy storage, and then the motor's connection
decides the design. An optimized design must keep margins on *all* its active
limits to survive manufacturing; checking random samples is not enough to
show that.

Limitations: planar model on a rail, no friction, no rotor inertia, rigid
crank stop, no joint-strength check, one six-bar type (Stephenson), the spring
optimizations do not converge to a single design, and the benchmark is exact
only for a point mass.
