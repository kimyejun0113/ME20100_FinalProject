"""Fixed example designs used by the tests."""

import numpy as np

SINGLE_LINK = {
    "crank_length": 0.15,
    "crank_start": np.radians(-20.0),
    "crank_travel": np.radians(-60.0),
}

# A feasible four-bar leg (found by an early optimizer run, then frozen here).
FOURBAR = {
    "crank_length": 0.06617,
    "coupler_length": 0.09304,
    "rocker_length": 0.07308,
    "rocker_pivot_x": 0.03198,
    "rocker_pivot_y": -0.11005,
    "branch": 0.0,
    "foot_x": 0.13373,
    "foot_y": 0.09096,
    "crank_start": -3.00263,
    "crank_travel": 1.39192,
}

SPRING = {"spring_stiffness": 0.8, "spring_preload": 1.2}

# A feasible six-bar leg (from an early, unconverged optimizer run).
SIXBAR = {
    "crank_length": 0.07499,
    "coupler_length": 0.13814,
    "rocker_length": 0.11373,
    "rocker_pivot_x": -0.05901,
    "rocker_pivot_y": 0.02335,
    "branch": 1.0,
    "attach_x": 0.04005,
    "attach_y": -0.00118,
    "shank_length": 0.14852,
    "link6_length": 0.11482,
    "link6_pivot_x": 0.06167,
    "link6_pivot_y": -0.13885,
    "branch_2": 0.0,
    "foot_x": 0.18266,
    "foot_y": 0.00078,
    "crank_start": 0.4289,
    "crank_travel": -0.74567,
}
