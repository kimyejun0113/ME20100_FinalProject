# ME20100 Final Project

**Same motor, highest jump: linkage design optimization of a jumping robot leg**

KAIST ME20100 (Programming for Mechanical Engineering Problem Solving), Fall 2026.

## Problem

Given one motor with a linear torque-speed curve and a size limit, which leg
mechanism (single link, four-bar, six-bar, with or without a spring) makes a
one-legged robot jump highest, and how does that design differ from the one
that produces the largest static foot force?

Each candidate mechanism has different equations of motion. Instead of
deriving them by hand for every topology, the project builds a small planar
rigid-body simulator (`linkjump`) that assembles and solves the equations
from a list of bodies and joints, and runs the design study on top of it.

## Status

Work in progress.

| Module | Role | State |
|---|---|---|
| `linkjump/model.py` | bodies, body-fixed points, `Model` container | done |
| `linkjump/constraints.py` | revolute joint, coordinate lock | done |
| `linkjump/forces.py` | gravity | done (spring, motor to come) |
| `linkjump/assembly.py` | Newton solve for a closed configuration | done |
| `linkjump/dynamics.py` | constrained equations of motion, integration | done |
| ground contact, take-off | | to do |
| mechanism input files, optimizer, comparison | | to do |

Validation so far (`tests/`): pendulum period against the exact elliptic-integral
solution, joint reaction against the weight of a hanging bar, four-bar position
against the closed-form solution over a full crank turn, and energy
conservation for the pendulum, double pendulum and four-bar.

## Setup

```
python -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
```

## Running the tests

```
pytest
```
