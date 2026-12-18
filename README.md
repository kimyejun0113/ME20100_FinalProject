# LinkJump: optimization and automatic design of a motor-driven jumping leg

[![tests](https://github.com/kimyejun0113/ME20100_FinalProject/actions/workflows/tests.yml/badge.svg)](https://github.com/kimyejun0113/ME20100_FinalProject/actions/workflows/tests.yml)

KAIST ME20100 (Programming for Mechanical Engineering Problem Solving), Fall 2026, final project.

**You give a target jump height, the robot's body mass, the space the leg may
use and the manufacturing tolerances. The program chooses a motor, designs the
link dimensions of the leg, simulates the jump and checks that the leg still
meets every design rule when it is built with those tolerances.**

It is built on a study of one question: *how much mechanism complexity is
worth it?* A self-written planar multibody engine, a differential-evolution
optimizer and a point-mass theory benchmark compare a single link, a four-bar
and a six-bar leg (Q1 to Q6); the findings then became the design tool (Q7).

![design tool window](docs/app.png)

| Document | For |
|---|---|
| this README | what the program does, how to run it, the main results |
| [`REPORT.md`](REPORT.md) | the short report: problem, approach, implementation, testing, results (Korean; `python scripts/make_report_pdf.py` prints it to a PDF) |
| [`docs/TECHNICAL_REPORT.md`](docs/TECHNICAL_REPORT.md) | full technical documentation: every derivation, table, figure and test |
| [`docs/QA.md`](docs/QA.md) | the questions a reviewer would ask about the methods, answered |

## 1. What it does

Walking and running are repeated pushes of a leg against the ground, and a
running step even has a flight phase. The project isolates one such push and
simplifies it to a vertical jump on the spot: what is left is how well the leg
passes the motor's power to the body, without balance or gait control.

A small legged robot has one electric motor. A leg linkage turns the motor's
rotation into an extension of the leg that pushes the body up. Its leverage
r = d(height)/d(crank angle) decides how the motor's torque and speed reach
the body (force = torque / r, body speed = motor speed x r), and the link
dimensions decide how r changes along the stroke. Choosing those dimensions,
and the motor, is the design problem.

**Input and output of the design tool** (example in `results/design_example/`):

| Input | Example | Output | Example |
|---|---|---|---|
| target jump height | 100 mm | motor chosen from a catalog of 35 | 30 W motor: 4 N m, 30 rad/s, 0.40 kg |
| body mass without the motor | 0.85 kg | link dimensions of the four-bar | crank 68.8 mm, coupler 71.9 mm, rocker 118.4 mm, ... |
| leg size (space the leg may use) | 150 x 300 mm | jump height, stroke | 120.5 mm, 114 mm stroke |
| manufacturing tolerances | +-0.5 mm, +-1 deg | design rules it rests on | box, foot slide, ground clearance |
| margins against tolerances | on | tolerance check | 0 of 512 tolerance corners break a rule; 50 of 50 random built legs pass |
| | | files | `design.json`, `leg.png`, `jump.gif`, `report.txt` |

**Why it needs a program.** The jump depends non-linearly on the link
dimensions (a small change can make the linkage jam); motor and linkage
interact, so the jump is only known by integrating the equations of motion;
nine design rules (transmission angle, box, foot slide, stroke, ...) must hold
at once, and none of 20 000 random four-bars met them all; one design
evaluation takes 27 ms on average (designs that break a rule are not
simulated) and the study needed 6.3 million of them; and an optimum sits on its limits, so manufacturing errors
of half a millimetre can break a rule.

## 2. How it works

```
 target jump, body mass, leg size, tolerances
   |
   v
 1. screen   surrogate model predicts the optimized jump with each of 35 motors    13 ms
   |         keeps those that reach the target even with its largest validated error
   v
 2. design   differential evolution optimizes the four-bar's 10 variables          2-3 min
   |         each candidate:  build the leg -> check the stroke (C0-C7)
   |                          -> simulate the jump (multibody engine) -> cost
   v
 3. check    all 512 corners of the tolerance box + 50 random built legs           ~15 s
   |         if a rule breaks: design again with margins, then with the next motor
   v
 motor, link dimensions, jump, tolerance check
```

| Part | Method | Why |
|---|---|---|
| Dynamics | body coordinates (x, y, angle per link) + constraint equations, Lagrange multipliers, Baumgarte stabilization; DOP853 with take-off events | one solver for every linkage; the multipliers are the joint and ground forces, so take-off (ground force = 0) is found directly |
| Optimization | differential evolution, 16 processes, several seeds | discontinuous cost, integer variables, no gradient; seeds expose local optima |
| Benchmark | point-mass theory (`theory.py`), no code shared with the simulator | tells how much is left to gain (a benchmark for a point mass, not a strict bound) |
| Manufacturing | Monte Carlo + all 2^9 corners of the tolerance box | samples show what is typical, corners what is possible |
| Surrogate | point-mass ideal transmission + 3 fitted constants (leg mass, stroke limit, efficiency) | predicts an optimization in < 1 ms with a measured error, used as the screening margin |

The code has three layers: an engine that knows only bodies, joints and
forces (`model`, `constraints`, `compiled`, `forces`, `assembly`,
`dynamics`); the leg layer that turns a design vector into a jump and a cost
(`legs`, `kinematics`, `feasibility`, `jump`, `problem`, `optimize`,
`theory`, `robustness`, `study`); and the design tool (`dataset`,
`surrogate`, `design`, `app`). Details: technical report sections 3 and 6.9.

## 3. Main results

The study robot: 1 kg body, one 10 W geared motor (2 N m, 20 rad/s), leg in
a 150 x 300 mm box. The findings hold for this motor, this box, these design
rules and the three leg types optimized.

| Design | Jump | Share of the point-mass benchmark for its stroke |
|---|---|---|
| Single link | 34.5 mm | 84.0 % |
| **Four-bar** | **43.9 mm** | **99.8 %** |
| Six-bar | 42.7 mm | 99.2 % |
| Four-bar optimized for the largest static force | 4.0 mm | 14.8 % |
| Four-bar with margins on every rule (passes the tolerance check) | 41.5 mm | 99.7 % |
| Four-bar + spring (braking / free-wheeling motor) | 292 / 378 mm | (stores energy) |

* **Q1 The strongest leg is the worst jumper.** 5.5 times the foot force,
  4 mm jump: its leverage is so small that the motor runs close to its
  no-load speed, where little torque is left. The best jumper keeps the motor near half
  its no-load speed, where its power is largest.
* **Q2, Q3 A four-bar was enough** in the conditions studied: 99.8 % of the
  point-mass benchmark for its stroke; the rest of the gap to the motor's
  48 mm power limit is the finite stroke.
* **Q4 More complexity did not pay.** The six-bar (7 more variables) jumps
  less; a 1.5x larger leg gains 0.1 mm; a well-chosen constant gear ratio is
  only 2 % below the four-bar.
* **Q5 Energy storage does:** a spring wound up by the motor gives 6.6 times
  the jump with an ordinary DC motor, which brakes above its no-load speed.
  The 378 mm of the free-wheeling case need a clutch that disconnects the motor.
* **Q6 Manufacturing.** +-0.5 mm, +-1 deg errors change the jump by < 1.5 %,
  but 80 % of built optimal four-bars break a rule. Margins on every active
  rule cost 5.5 % of the jump and pass all 512 tolerance corners.
* **Q7 Automatic design.** The surrogate model, fitted on 24 optimized
  robots, predicts the optimized jump of 8 unseen robots inside the fitted
  ranges with 1.7 % mean and 3.6 % largest error (11.6 % for 8 robots with
  one input outside the ranges). It also caught 15 of 17 optimization runs
  that stopped in a local optimum.

| Performance | |
|---|---|
| screening 35 motors with the surrogate | 13 ms |
| one surrogate prediction | < 1 ms |
| one optimization | about 1 min with 16 processes (about 1000 s of process time) |
| full study (17 cases, 6.3 million design evaluations, 16 processes) | 2 h 58 min |
| speed-up of the vectorized engine | 2.8x (four-bar) to 3.6x (six-bar) |
| tests | 175 (unit, integration, system), on Linux and Windows in CI |

## 4. Quick start

Python 3.10 or newer.

```
pip install -r requirements.txt
```

Open the design tool window. "Open a design" shows a saved design at once
(the example, or any design of the study) and plays the jump; "Design the
leg" designs a new one (2 to 3 minutes):

```
python -m linkjump.app
```

The same from the command line, from a target jump height, or for a given
motor:

```
python -m linkjump.design --target 100 --body-mass 0.85 --size 1.0 --output my_leg
python -m linkjump.design --stall-torque 3 --no-load-speed 15 --mass 1.5 --size 1.2 --optimize --output my_leg
```

Try the whole study pipeline on a small case (about half a minute):

```
python -m linkjump.study --config configs/quick.json --output results_quick
```

## 5. Tests and reproduction

```
pytest                      # 175 tests, 3 to 5 minutes; add -m "not slow" to skip the long ones
```

The tests check, among others, the whole simulator against an independently
derived one-coordinate Lagrange model (agreement better than 3e-7), the
pendulum period against the elliptic integral, energy conservation, the
optimizer against an exhaustive grid, and the design tool's redesign when a
leg breaks a rule within the tolerances. GitHub Actions runs them on every
push on Linux and Windows.

Reproduce the results in `results/` (about 3 hours with 16 processes), redraw
the figures only, remake the surrogate data (about 2 hours) and refit it,
profile, and rebuild the report:

```
python -m linkjump.study --config configs/default.json
python -m linkjump.study --figures-only
python -m linkjump.dataset
python -m linkjump.surrogate
python scripts/profile_evaluation.py
python scripts/benchmark.py
python scripts/check_corner_heights.py   # jump at all 512 tolerance corners
python scripts/check_rotor_inertia.py    # what a rotor inertia would change
python scripts/make_report_pdf.py
```

## 6. Limits

Planar model on a vertical rail; no friction, rotor inertia, landing or joint
strength; rigid crank stop. The neglected rotor inertia matters for a real
geared motor: with an assumed 0.01 kg m^2 at the crank the 100 mm example
jumps only 91 mm, so the inertia of the chosen motor has to be added to the
model before building a leg. The point-mass benchmark is exact only for a
point mass. The design tool designs four-bars only; its surrogate is
validated for stall torque 1-4 N m, no-load speed 10-40 rad/s, body mass
0.5-2 kg and leg size 0.6-1.4 (outside, its larger extrapolation error is
used as margin); the motor catalog is an example made from a scaling rule,
not real products. "Passes the tolerance check" means: meets the model's
design rules at every corner of the given tolerance box. All limitations:
technical report section 9.

## 7. Use of AI tools

The code, tests and documents were written with Claude Code (see the commit
history); ChatGPT and other AI tools were used to review them. The topic and
the direction of the project are the author's. The code was checked against
analytical solutions, an independently derived model and a theory benchmark
(section 5).
