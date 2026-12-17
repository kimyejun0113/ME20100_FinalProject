"""Data for the surrogate models: optimized four-bars for many robots.

A *robot* is what a user of the program chooses (the inputs):

    stall_torque   [N m]   motor torque at standstill
    no_load_speed  [rad/s] motor speed without load
    trunk_mass     [kg]    mass of the body the leg has to throw
    size_scale     [-]     size of the leg: the 150 x 300 mm box and every
                           length range of the design variables scaled

For each robot the four-bar is optimized for the jump height with the
complete program (multibody simulation, design limits, differential
evolution); this is the expensive, high-fidelity answer that the surrogate
models of `linkjump/surrogate.py` learn to predict.

Four sets of robots:

    train          24 robots, Latin hypercube in the input ranges (log scale)
    test            8 other robots in the same ranges (interpolation)
    extrapolation   8 robots with one input outside its range
    repeat          the baseline robot (the study's motor and size) with
                    three seeds: how close the lighter optimizer used here
                    comes to the study's 43.90 mm, i.e. the noise in the data

Every optimization runs on one process and 16 of them run at the same time
(scripts/benchmark.py: this wastes less than splitting one optimization over
16 processes). The optimizer is lighter than in the study (100 designs per
generation instead of 150, 350 generations instead of 600). One seed was not
enough: one of the three repeats of the baseline robot stopped in a local
optimum (32 instead of 44 mm). Every robot is therefore optimized with two
seeds and the better design is kept (`best_runs`).

Results are appended to `results/surrogate/dataset.jsonl` one line per run,
so an interrupted run continues where it stopped:

    python -m linkjump.dataset                # about 2 hours with 16 processes
"""

from __future__ import annotations

import argparse
import json
import os
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np

INPUTS = ("stall_torque", "no_load_speed", "trunk_mass", "size_scale")
INPUT_RANGES = {
    "stall_torque": (1.0, 4.0),
    "no_load_speed": (10.0, 40.0),
    "trunk_mass": (0.5, 2.0),
    "size_scale": (0.6, 1.4),
}
BASELINE = {"stall_torque": 2.0, "no_load_speed": 20.0, "trunk_mass": 1.0, "size_scale": 1.0}
# One input outside its range at a time, the others at the baseline.
EXTRAPOLATION = (
    ("stall_torque", 0.7), ("stall_torque", 6.0),
    ("no_load_speed", 7.0), ("no_load_speed", 60.0),
    ("trunk_mass", 0.35), ("trunk_mass", 3.0),
    ("size_scale", 0.45), ("size_scale", 1.7),
)
# Lighter than the study (population 15 per variable, 600 generations, 5
# seeds); the "repeat" set measures what this costs in accuracy.
OPTIMIZER = {"population": 10, "max_generations": 250, "zoom_stages": 2,
             "zoom_generations": 50, "tolerance": 1e-6}
N_TRAIN, N_TEST, N_REPEAT = 24, 8, 3
ROOT = Path(__file__).resolve().parent.parent
DATA_FILE = ROOT / "results" / "surrogate" / "dataset.jsonl"


def latin_hypercube(n: int, seed: int) -> list[dict]:
    """`n` robots spread over the input ranges: each range (log scale) is cut
    into n strata and every stratum is used exactly once per input."""
    rng = np.random.default_rng(seed)
    robots = [{} for _ in range(n)]
    for name in INPUTS:
        low, high = np.log(INPUT_RANGES[name])
        strata = (rng.permutation(n) + rng.uniform(size=n)) / n
        for robot, u in zip(robots, strata):
            robot[name] = float(np.exp(low + u * (high - low)))
    return robots


def robot_sets() -> dict[str, list[dict]]:
    extrapolation = [{**BASELINE, name: value} for name, value in EXTRAPOLATION]
    return {"train": latin_hypercube(N_TRAIN, seed=1),
            "test": latin_hypercube(N_TEST, seed=2),
            "extrapolation": extrapolation,
            "repeat": [dict(BASELINE) for _ in range(N_REPEAT)]}


def in_range(robot: dict) -> bool:
    return all(INPUT_RANGES[k][0] <= robot[k] <= INPUT_RANGES[k][1] for k in INPUTS)


def robot_case(robot: dict) -> dict:
    """The study case of a robot: a four-bar optimized for the jump height."""
    return {"name": "robot", "topology": "fourbar", "objective": "jump",
            "parameters": {"stall_torque": robot["stall_torque"],
                           "no_load_speed": robot["no_load_speed"],
                           "trunk_mass": robot["trunk_mass"]},
            "size_scale": robot["size_scale"]}


def optimize_robot(config: dict, robot: dict, seed: int = 0, workers: int = 1,
                   optimizer: dict = OPTIMIZER) -> dict:
    """Optimize the four-bar of one robot. Returns the inputs, the design and
    the quantities the surrogate models use."""
    from .optimize import optimize
    from .study import _metrics, make_problem

    problem = make_problem(config, robot_case(robot))
    run = optimize(problem, seed=seed, workers=workers, **optimizer)
    result = {"robot": robot, "seed": seed, "feasible": run.feasible, "values": run.values,
              "elapsed": run.elapsed, "n_evaluations": run.n_evaluations}
    if run.feasible:
        evaluation = problem.evaluate(run.x, simulate=True)
        m = _metrics(evaluation)
        result.update({key: m[key] for key in (
            "height", "stance_rise", "total_mass", "power_limited_height", "ideal_height",
            "fraction_of_ideal", "leverage_start", "leverage_mean", "leverage_end",
            "max_motor_speed", "active_limits", "takeoff_velocity")})
    else:
        result["reasons"] = problem.evaluate(run.x, simulate=True).reasons
    return result


def _task(args):
    config, set_name, index, robot, seed = args
    result = optimize_robot(config, robot, seed)
    result.update({"set": set_name, "index": index})
    return result


def tasks(sets: dict[str, list[dict]]) -> list[tuple[str, int, dict, int]]:
    """(set, index, robot, seed) of every run: seeds 0 and 1 for every robot,
    the repeats of the baseline robot with one seed each (0, 1, 2)."""
    out = []
    for set_name, robots in sets.items():
        if set_name == "repeat":
            out += [(set_name, i, robot, i) for i, robot in enumerate(robots)]
        else:
            out += [(set_name, i, robot, seed) for seed in (0, 1) for i, robot in enumerate(robots)]
    return out


def load_runs(path: Path = DATA_FILE) -> list[dict]:
    if not path.exists():
        return []
    with open(path, encoding="utf-8") as file:
        return [json.loads(line) for line in file if line.strip()]


def best_runs(runs: list[dict]) -> list[dict]:
    """The best run (highest jump) of every robot; one entry per robot."""
    best: dict[tuple, dict] = {}
    for run in runs:
        key = (run["set"], run["index"])
        height = run.get("height", -1.0) if run["feasible"] else -1.0
        if key not in best or height > (best[key].get("height", -1.0) if best[key]["feasible"] else -1.0):
            best[key] = run
    return sorted(best.values(), key=lambda r: (r["set"], r["index"]))


def extra_tasks(robots: list[tuple[str, int]], seeds: tuple[int, ...]) -> list[tuple[str, int, dict, int]]:
    """More seeds for chosen robots (see `--rerun`)."""
    sets = robot_sets()
    return [(s, i, sets[s][i], seed) for s, i in robots for seed in seeds]


def generate(config: dict, path: Path = DATA_FILE, processes: int | None = None,
             extra: list[tuple[str, int, dict, int]] = ()) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    done = {(r["set"], r["index"], r["seed"]) for r in load_runs(path)}
    todo = [t for t in [*tasks(robot_sets()), *extra] if (t[0], t[1], t[3]) not in done]
    processes = processes or max(1, (os.cpu_count() or 2) - 2)
    print(f"{len(todo)} optimizations to run ({len(done)} already done), {processes} at a time",
          flush=True)
    start = time.perf_counter()
    with Pool(processes) as pool, open(path, "a", encoding="utf-8") as file:
        for k, result in enumerate(pool.imap_unordered(
                _task, [(config, s, i, robot, seed) for s, i, robot, seed in todo]), 1):
            file.write(json.dumps(result) + "\n")
            file.flush()
            height = f"{1000 * result['height']:.1f} mm" if result["feasible"] else "no feasible design"
            print(f"  [{k}/{len(todo)}] {result['set']} {result['index']} seed {result['seed']}: "
                  f"{height}  ({result['elapsed']:.0f} s, {time.perf_counter() - start:.0f} s total)",
                  flush=True)


def main(argv=None) -> None:
    from .study import load_config

    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--config", default="configs/default.json")
    parser.add_argument("--output", default=str(DATA_FILE))
    parser.add_argument("--processes", type=int, default=None)
    parser.add_argument("--rerun", default="", help="robots to optimize with more seeds, e.g. train:1,test:3")
    parser.add_argument("--seeds", default="2,3", help="seeds for --rerun")
    args = parser.parse_args(argv)
    robots = [(item.split(":")[0], int(item.split(":")[1])) for item in args.rerun.split(",") if item]
    extra = extra_tasks(robots, tuple(int(s) for s in args.seeds.split(","))) if robots else []
    generate(load_config(args.config), Path(args.output), args.processes, extra)


if __name__ == "__main__":
    main()
