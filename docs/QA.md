# Questions a reviewer would ask, with answers

Short answers to the questions that test whether the program is understood,
not only whether it runs. Each answer points to the code or the test that
shows it.

## The problem

**Why a jump, when robots are meant to walk and run?**
The jump is a simplification of them. Each step is a leg pushing the body off
the ground, and in running the body then flies, like a small jump. One vertical
jump keeps that push, where motor and linkage do their work, and leaves out
gait and balance control, so linkages can be compared. The height gives the
flight time, 2 sqrt(2 h / g): 0.19 s for the four-bar's 43.9 mm. It says nothing
about repeated steps or the reuse of landing energy.

## The simulator

**Why does the four-bar leg have 12 coordinates and 11 constraints?**
Every body has three coordinates (x, y, angle): trunk, crank, coupler, rocker
= 4 x 3 = 12. The constraints are: the trunk on its vertical rail (x and angle
locked, 2 equations), four revolute joints (hip, crank-coupler, coupler-rocker,
rocker pivot, 2 equations each = 8) and the foot on the ground (1 equation).
12 - 11 = 1 degree of freedom: the crank angle, which the motor drives
(`legs.py`; `tests/test_legs.py` checks DOF = 1 for every topology).

**How does a Lagrange multiplier become the ground force?**
The equations of motion are M a + Phi_q^T lam = Q (`dynamics.py`). Each
multiplier is the size of the force that keeps its constraint satisfied. The
ground constraint is "foot height = 0", whose Jacobian row is the foot's
vertical direction, so its multiplier is the vertical force between ground
and foot (`GroundContact.normal_force` returns -lam because of the sign
convention). Real ground can only push, so take-off is the event "this force
falls to zero" (`jump.py`). The joint forces come for free in the same way.

**Why is Baumgarte stabilization needed?**
The constraints are imposed on accelerations (the second derivative of
Phi = 0). Integration error then lets position and velocity errors grow
unchecked: the joints slowly come apart. Baumgarte replaces the acceleration
condition by one that makes any error decay like a damped oscillator
(alpha = beta = 20 1/s). Measured joint error stays below 3e-11 m
(`tests/test_pendulum.py`, `tests/test_fourbar.py`).

**How was the independent one-coordinate model derived?**
`tests/reference_1dof.py` writes every body position as a closed-form function
of the crank travel s (circle intersection for the four-bar). The kinetic
energy is then T = 1/2 M(s) s'^2 with
M(s) = sum(m_i (x_i'^2 + y_i'^2) + J_i phi_i'^2), and Lagrange's equation gives
M(s) s'' + 1/2 M'(s) s'^2 = motor torque + spring torque - dV/ds. It imports
nothing from the simulator. The two agree to better than 3e-7 in height,
take-off speed and push time (`tests/test_jump.py`).

**Is energy conservation enough to show that the simulator is right?**
No. A simulator with a wrong but conservative model (say a link of the wrong
length, or the wrong inertia) also conserves energy. Energy balance catches
integration and bookkeeping errors; correctness of the model needs comparisons
with known answers: the pendulum period, the closed-form four-bar position,
and above all the independent one-coordinate model.

**Why DOP853?**
The motion is smooth, short (0.2 s) and not stiff. It was measured
(`scripts/benchmark.py`, TECHNICAL_REPORT.md section 7): for a height error of about
1e-10, DOP853 needs 596 right-hand sides and 43 ms, LSODA 60 ms, RK45 77 ms and
the implicit Radau 257 ms. An implicit method pays for Jacobians and linear
solves that a non-stiff problem does not need. Dense output locates the
take-off event precisely, and tightening the tolerance 100x changes the height
by less than 1e-5 % (`results/summary.md`).

**Why 16 processes, if they give only 4 to 6 times the speed?**
Measured: on a fixed batch of designs the workers are busy 93 % of the time, so
the program does not wait; but each evaluation takes 2.6 times longer with 16
processes than with one. The laptop processor has 4 performance cores (two
threads each), 8 efficiency cores and 2 low-power cores, all on one power
budget: the clock drops as more cores work. Differential evolution loses a
little more because a generation waits for its slowest design. 16 processes are
still the fastest setting (7.8 s against 8.9 s with 8), and the result is the
same for every number of processes.

## The design question

**Why does the strongest leg not jump highest?**
Force at the foot = motor torque / leverage, body speed = motor speed x
leverage. A large force needs a small leverage, and then even the no-load
speed of the motor (20 rad/s) gives a body speed of only 0.31 m/s, and the
motor delivers almost no torque at that speed. A jump needs power, force x
speed, and a linear motor gives its peak power (Ts w0 / 4 = 10 W) at half its
no-load speed. The best jumper chooses its leverage to stay there.

**Why differential evolution and not a gradient method?**
The cost jumps between feasible and infeasible designs, one variable is an
integer (assembly branch), many random designs cannot even be assembled, and
there is no gradient of "jump height of a simulated leg". Differential
evolution needs only cost values, handles bounds and integers, and evaluates a
population at a time, so it runs in parallel. Because it is random, every case
is run with several seeds; the agreement between them is reported.

**What does "99.8 % of the benchmark" mean, and why can a design exceed it?**
The benchmark (`theory.py`) is the best take-off speed of a *point mass* pushed
over the same stroke by an ideal transmission. It is exact for a point mass.
The simulated leg has links with mass and inertia, which can store kinetic
energy in the middle of the push and give some back to the body before
take-off. That is how the 35 deg design reaches 100.006 %. So the benchmark
measures how much is left to gain; it is not a proof that no leg can do
better, and it says nothing about mechanisms that were not optimized.

**Why can a spring beat the motor's power limit?**
The power limit bounds the energy the motor can deliver *during* the push
(10 W x 0.2 s). A spring is wound up slowly *before* the jump, so its energy
is not limited by power, only by the motor's holding torque (limit C7) and the
allowed wind-up. It releases about 4.4 J in a fraction of a second.

**Why both Monte Carlo and a worst-case analysis?**
Monte Carlo answers "what is typical": the share of built legs that meet the
rules. It cannot answer "what is possible": with 9 independent errors a random
sample almost never sits near the worst corner, so no violation in 200 samples
does not mean none can occur (the 35 deg design: 0 of 200 samples, but 16 of
512 corners). The worst-case stack-up linearizes each margin, sets every error
to the end of its band that hurts most, and checks that corner and all 512.

**Is the jump simulated at all 512 corners?**
Not by the program: it checks the design rules there (a quasi-static sweep of
the stroke) and simulates the jump at the one corner that a linear estimate
predicts to be the lowest. `scripts/check_corner_heights.py` does simulate all
of them. For the design with margins and the 100 mm example the estimate found
the true lowest corner (40.8 and 117.4 mm); for the highest jumper it did not
(43.3 mm estimated, 43.1 mm true).

**What does the missing rotor inertia change?**
It is the largest gap between the model and a real motor. A rotor behind a
gearbox acts on the crank with the gear ratio squared. With an assumed 0.01
kg m^2 at the crank (`scripts/check_rotor_inertia.py`, saved designs, not
optimized again) the four-bar still jumps 43.4 mm, but the 100 mm example only
90.7 mm and the spring design for a braking motor 196 mm. The free-wheeling
spring design needs a clutch that disconnects the rotor.

**Is the design the global optimum? Is 3.6 % a guaranteed error?**
Neither. Differential evolution returns the best design it has tried; several
seeds and the point-mass benchmark are evidence that little is left, not a
proof. The motor is the lightest one in the catalog that the surrogate predicts
to reach the target. 3.6 % is the largest error seen on 8 test robots. The
final jump height always comes from the simulation, not from the surrogate.

## The design tool and the surrogate model (section 6.9)

**The point-mass theory is fast and already gives 43.3 mm for the study's
robot (43.9 mm optimized). Why fit another model to data?**
The theory alone gives 48.3 mm there, not 43.3 mm: the power limit, which
ignores the stroke, the leg mass and the box. On the 8 test robots it is off
by 63 % on average and up to a factor of 3 (strong motors are limited by the
box, not by power). The 43.3 mm comes from the theory *plus* three numbers
that only an optimized design can give: how long a stroke fits in the box,
how heavy the leg is, how close the linkage comes to the ideal. Calibrated on
the study's one robot, that model is already good (2.7 % mean error on the
test robots), and that is the honest answer: the physics does most of the
work. What the 40 optimized robots add is (1) a stroke limit that depends on
the motor (the crank-travel term, which one robot cannot reveal), lowering the
largest error from 6.1 to 3.6 % inside the ranges and from 18.6 to 11.6 %
outside, and (2) a *measured* largest error. The tool needs that number: it is
the safety margin when it screens motors, and the threshold below which it
treats an optimization as stuck.

**Then what is the model for? The optimizer still designs the leg.**
Two things the optimizer cannot do cheaply. Choosing a motor: a catalog of 35
motors would need 35 optimizations (about a minute each on 16 processes, and
two seeds to be safe); the model screens all of them in about 10 ms and the
optimizer runs for the one it picks. Checking the optimizer: one run stops in
a local optimum fairly often (17 of 86 runs more than 3 % below the best seed
of their robot, up to 56 %). Such a run is efficient for its own short stroke,
so the point-mass benchmark does not notice it; a jump well below the model's
prediction does (15 of 17 caught). The model does not design links; it cannot,
since it knows only the inputs.

**Why is the neural network not the main model? The lecture examples use one.**
It was tried, with its size chosen by cross-validation on the training robots
only. Inside the ranges it is slightly more accurate (1.2 % against 1.7 %
mean), outside it is not (9.1 % against 11.6 % worst case, and a quadratic is
better than both: 6.9 %). With 24 points and 4 inputs a 15-coefficient
quadratic already fits as well, and the physics model does with 3 constants
that mean something (42 g of leg per unit size, 147 mm of stroke, 96 deg of
crank travel, 101 % of the ideal) and stays within about 1 % of the motor's
power limit by construction.
The model that is chosen is the simplest one that is accurate enough and
whose error is known.

**How trustworthy are the reference values of the data?**
Each robot was optimized twice (different seeds) and the better design kept;
the repeat of the study's robot shows why (43.56, 43.55 and 32.23 mm). The
three robots whose best design was more than 3 % below the prediction got two
more seeds: one was stuck (96.5 to 101.2 mm), for two all four seeds agreed,
so there the model is wrong (a 60 rad/s motor: 11.6 % too high). Reruns can
only raise a reference value, towards the true optimum; robots that were not
rerun can still be a little too low.

## The code

**Why did vectorization make it faster, and what is its complexity?**
Profiling showed that most of the time went into Python-level calls that
build tiny 2 x 2 matrices joint by joint (about 40 `rotation` calls per
evaluation of the equations of motion). The work is O(number of joints)
either way; vectorizing (`compiled.py`) does the same arithmetic with a few
array operations, one sine and cosine per body, so the constant factor of
Python call overhead disappears: 2.8x (four-bar) to 3.6x (six-bar) faster.
The two versions agree to 1e-13 (`tests/test_compiled.py`).

**How do you know that a saved result can be reproduced?**
Every design is saved with its configuration; `evaluate_record` rebuilds and
re-simulates it (`tests/test_system.py`). Differential evolution is seeded,
and the result does not depend on the number of worker processes
(`tests/test_optimize.py`). The whole study was run again after the review
fixes. 15 of the 16 optimized cases gave the same designs, bit for bit. The
single link came out as its mirror image (crank angles flipped, same height to
1e-8 m): the fixes changed the penalty of some infeasible designs, and with it
the path of the random search. That is expected of a random search and is the
reason for several seeds.
