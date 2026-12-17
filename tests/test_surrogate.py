"""Unit tests of the surrogate models and of the robot sampling
(linkjump/dataset.py, linkjump/surrogate.py). No optimization is run: the
"optimized" robots are made by a model with known constants, so the fit must
find those constants again."""

import numpy as np
import pytest

from linkjump.dataset import (BASELINE, INPUT_RANGES, INPUTS, best_runs, in_range, latin_hypercube,
                              robot_sets, tasks)
from linkjump.surrogate import (LogPolynomialModel, NeuralNetworkModel, PhysicsModel, errors, fit_and_validate,
                                smooth_min)
from linkjump.theory import PointMassRobot

TRUE = PhysicsModel(mu=0.05, c_box=0.16, c_crank=1.9, eta=0.98)


def fake_runs(model=TRUE, noise=0.0, seed=0):
    """Runs as linkjump.dataset writes them, with heights from `model`."""
    rng = np.random.default_rng(seed)
    runs = []
    for set_name, robots in robot_sets().items():
        for index, robot in enumerate(robots):
            p = model.predict_one(robot)
            runs.append({"set": set_name, "index": index, "seed": 0, "robot": robot, "feasible": True,
                         "height": p["height"] * (1 + noise * rng.standard_normal()),
                         "stance_rise": p["stroke"], "total_mass": p["total_mass"], "elapsed": 60.0})
    return runs


def test_latin_hypercube_uses_every_stratum_once_per_input():
    n = 12
    robots = latin_hypercube(n, seed=3)
    for name in INPUTS:
        low, high = np.log(INPUT_RANGES[name])
        u = (np.log([r[name] for r in robots]) - low) / (high - low)
        assert sorted(np.floor(u * n).astype(int)) == list(range(n))


def test_robot_sets_test_robots_are_new_and_extrapolation_is_outside():
    sets = robot_sets()
    assert all(in_range(r) for r in sets["train"] + sets["test"])
    assert not any(in_range(r) for r in sets["extrapolation"])
    train = {tuple(r.values()) for r in sets["train"]}
    assert not any(tuple(r.values()) in train for r in sets["test"])
    # one input outside at a time, the rest at the baseline
    for robot in sets["extrapolation"]:
        assert sum(robot[k] != BASELINE[k] for k in INPUTS) == 1
    assert [t[3] for t in tasks(sets) if t[0] == "repeat"] == [0, 1, 2]


def test_best_run_of_a_robot_is_the_highest_feasible_one():
    runs = [{"set": "test", "index": 0, "feasible": True, "height": 0.040},
            {"set": "test", "index": 0, "feasible": False},
            {"set": "test", "index": 0, "feasible": True, "height": 0.043}]
    assert best_runs(runs)[0]["height"] == 0.043


def test_smooth_minimum_is_close_to_the_smaller_value():
    assert smooth_min(1.0, 100.0) == pytest.approx(1.0, rel=1e-10)
    assert smooth_min(2.0, 2.0) == pytest.approx(2.0 * 2 ** (-1 / 6))     # the largest difference


def test_physics_model_without_limits_is_the_point_mass_theory():
    """Limiting case: no leg mass, an unlimited stroke and eta = 1 give the
    ideal transmission; a very long stroke approaches the power limit."""
    model = PhysicsModel(mu=0.0, c_box=0.3, c_crank=1e6, eta=1.0)
    x = {**BASELINE, "size_scale": 1.0}
    theory = PointMassRobot(1.0, 2.0, 20.0)
    assert model.predict_one(x)["height"] == pytest.approx(theory.ideal_height(0.3), rel=1e-9)
    long = PhysicsModel(mu=0.0, c_box=100.0, c_crank=1e6, eta=1.0)
    assert long.predict_one(x)["height"] == pytest.approx(theory.power_limited_height, rel=0.05)


def test_physics_model_trends():
    """More torque, less mass: higher. A faster motor of the same power needs a
    smaller leverage, so the crank-travel limit shortens the stroke."""
    h = lambda **kw: TRUE.predict_one({**BASELINE, **kw})["height"]
    assert h(stall_torque=3.0) > h() > h(stall_torque=1.5)
    assert h(trunk_mass=0.7) > h() > h(trunk_mass=1.5)
    assert TRUE.stroke({**BASELINE, "stall_torque": 1.0, "no_load_speed": 40.0}) < TRUE.stroke(BASELINE)


def test_fit_recovers_the_constants_of_noise_free_data():
    report, models = fit_and_validate(fake_runs())
    physics = models[0]
    assert physics.mu == pytest.approx(TRUE.mu, rel=1e-9)
    assert (physics.c_box, physics.c_crank, physics.eta) == pytest.approx(
        (TRUE.c_box, TRUE.c_crank, TRUE.eta), rel=1e-4)
    for set_name in ("train", "test", "extrapolation"):
        assert report["models"][0][set_name]["max_abs"] < 1e-6


def test_regressions_fit_a_power_law_exactly():
    rng = np.random.default_rng(1)
    robots = latin_hypercube(20, seed=4)
    a = rng.normal(size=len(INPUTS))
    heights = np.array([0.04 * np.prod([x[k] ** ai for k, ai in zip(INPUTS, a)]) for x in robots])
    for degree in (1, 2):
        model = LogPolynomialModel(degree).fit(robots, heights)
        assert model.predict(robots) == pytest.approx(heights, rel=1e-9)
    assert len(LogPolynomialModel(2).features(BASELINE)) == 15


def test_errors_are_relative():
    e = errors(np.array([1.1, 0.9]), np.array([1.0, 1.0]))
    assert e["mean_abs"] == pytest.approx(0.1) and e["max_abs"] == pytest.approx(0.1)


def test_neural_network_learns_a_smooth_function_and_chooses_by_cross_validation():
    pytest.importorskip("sklearn")
    robots = latin_hypercube(24, seed=5)
    heights = TRUE.predict(robots)
    model = NeuralNetworkModel(candidates=(((16, 16), 1e-2), ((16, 16), 10.0)), folds=4,
                               ensemble=2).fit(robots, heights)
    # heavy regularization flattens the network: cross-validation must reject it
    assert model.chosen == ((16, 16), 1e-2)
    assert set(model.cv_errors) == {"(16, 16) alpha=0.01", "(16, 16) alpha=10"}
    inside = latin_hypercube(8, seed=6)
    assert errors(model.predict(inside), TRUE.predict(inside))["max_abs"] < 0.05
