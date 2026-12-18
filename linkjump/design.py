"""Design tool: the leg (and the motor) for your robot.

The program's main use is automatic design: from what the user wants, to a
leg that is optimized, simulated and checked against manufacturing errors.
The surrogate model (linkjump/surrogate.py) is only a helper that saves
optimizations: it predicts the optimized jump in a millisecond, where an
optimization takes about a minute.

Inverse design (the main question of a designer):

    python -m linkjump.design --target 100 --body-mass 0.85 --size 1.0 --robust --output my_leg

    "My robot body weighs 0.85 kg without the motor and must jump 100 mm with a
    leg in a 150 x 300 mm box. Which motor, and which leg?"
      1. screen: the surrogate predicts the jump with every motor of a
         catalog (configs/motors.json; a heavier motor is stronger but adds
         mass) and keeps those predicted to reach the target even if the
         prediction is off by its largest error on unseen robots;
      2. design: the four-bar is optimized for the lightest of them (the
         next one if the optimized leg falls short);
      3. check: the design is re-simulated with manufacturing errors
         (all corners of the tolerance box and random samples).

Forward design ("I have this motor"):

    python -m linkjump.design --stall-torque 3 --no-load-speed 15 --mass 1.5 --size 1.2 [--optimize]

The same functions drive the window of `python -m linkjump.app`.
"""

from __future__ import annotations

import argparse
import json
import os
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

from .dataset import INPUT_RANGES, OPTIMIZER, ROOT, robot_case
from .surrogate import MODEL_FILE, PhysicsModel, load_physics_model

CONFIG_FILE = ROOT / "configs" / "default.json"
CATALOG_FILE = ROOT / "configs" / "motors.json"
# One optimization run stops in a local optimum fairly often (12 of 80 runs of
# the surrogate data ended more than 3 % below the other seed of the same
# robot). Such a run is not inefficient (it is close to the point-mass
# benchmark for its own, shorter stroke), so the benchmark cannot detect it;
# the surrogate can: a run that ends below the prediction by more than the
# model's largest error on unseen robots is repeated with the next seed.
MAX_SEEDS = 3
# Jump with margins on every limit / without, for the study's robot (section
# 6.7). The surrogate was fitted to designs without margins; for other robots
# the margins can cost more (docs/TECHNICAL_REPORT.md 6.9: 9 % below the screening), so a robust
# design is not judged by the stuck rule: it is always optimized with two seeds.
ROBUST_PENALTY = 41.49 / 43.90
ROBUST_SEEDS = 2


@dataclass
class Robot:
    stall_torque: float = 2.0     # N m
    no_load_speed: float = 20.0   # rad/s
    trunk_mass: float = 1.0       # kg
    size_scale: float = 1.0       # 1 = 150 x 300 mm box

    def __post_init__(self) -> None:
        for name, value in asdict(self).items():
            if not np.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be a positive number, got {value}")

    def inputs(self) -> dict:
        return asdict(self)

    def outside_data(self) -> list[str]:
        """Inputs outside the ranges the surrogate was fitted in."""
        return [k for k, (low, high) in INPUT_RANGES.items() if not low <= getattr(self, k) <= high]

    @property
    def box_mm(self) -> tuple[float, float]:
        return 150.0 * self.size_scale, 300.0 * self.size_scale


def predict(robot: Robot, model: PhysicsModel | None = None) -> dict:
    """Prediction of the surrogate model for `robot`, with a warning if the
    robot lies outside the data the model was fitted to."""
    if model is None:
        model = load_physics_model(MODEL_FILE) if MODEL_FILE.exists() else PhysicsModel()
    prediction = model.predict_one(robot.inputs())
    prediction["outside_data"] = robot.outside_data()
    # how far off the model was on robots it had not seen (results/surrogate/validation.md)
    errors = (model.validation or {}).get("extrapolation" if prediction["outside_data"] else "test")
    prediction["expected_error"] = errors
    return prediction


def robust_limits(config: dict) -> dict:
    """Design rules with margins against manufacturing errors: those of the
    study's design "fourbar_robust" (section 6.7 of docs/TECHNICAL_REPORT.md), which kept
    every rule at all corners of a +-0.5 mm / +-1 deg tolerance box."""
    for case in config["cases"]:
        if case["name"] == "fourbar_robust":
            return case["limits"]
    raise KeyError("configuration has no case 'fourbar_robust'")


def optimize_leg(robot: Robot, config_file: Path = CONFIG_FILE, seed: int = 0, robust: bool = False,
                 workers: int | None = None, optimizer: dict = OPTIMIZER, progress=None,
                 max_seeds: int = MAX_SEEDS) -> dict:
    """Optimize the four-bar of `robot` with the complete program. With
    `robust`, the design rules carry the margins of `robust_limits` and the
    leg is optimized with ROBUST_SEEDS seeds. Without margins, a run that ends
    clearly below the surrogate's prediction (`suspicious_run`) is repeated
    with the next seed, up to `max_seeds` runs. The best run is kept.
    Returns the saved-design record (as in results/designs/), the
    configuration, the evaluation and every run."""
    from .optimize import optimize
    from .study import _record, load_config, make_problem

    config = load_config(config_file)
    case = {**robot_case(robot.inputs()), "name": "my_leg",
            "label": f"Four-bar for {robot.stall_torque:g} N m, {robot.no_load_speed:g} rad/s, "
                     f"{robot.trunk_mass:g} kg"}
    if robust:
        case["limits"] = robust_limits(config)
    problem = make_problem(config, case)
    workers = workers or max(1, (os.cpu_count() or 2) - 2)
    prediction = predict(robot)
    best, runs = None, []
    for k in range(max_seeds):
        run = optimize(problem, seed=seed + k, workers=workers, progress=progress, **optimizer)
        evaluation = problem.evaluate(run.x, simulate=True)
        record = _record(case, run.values, evaluation)
        height = record["metrics"]["height"] if record["feasible"] else 0.0
        runs.append({"seed": seed + k, "feasible": record["feasible"], "elapsed": run.elapsed,
                     "height": height, "n_evaluations": run.n_evaluations})
        if best is None or (record["feasible"] and (not best[0]["feasible"] or
                                                    record["metrics"]["height"] > best[0]["metrics"]["height"])):
            best = (record, evaluation, run)
        if robust:
            if k + 1 >= min(ROBUST_SEEDS, max_seeds):
                break
        elif not suspicious_run(height, prediction):
            break
    record, evaluation, run = best
    record.update({"robot": robot.inputs(), "robust": robust, "seed": run.seed, "runs": runs,
                   "elapsed": sum(r["elapsed"] for r in runs),
                   "n_evaluations": sum(r["n_evaluations"] for r in runs)})
    return {"config": config, "record": record, "evaluation": evaluation}


def suspicious_run(height: float, prediction: dict) -> bool:
    """True if an optimized jump (design without margins) is so far below the
    surrogate's prediction that the run has probably stopped in a local
    optimum: further below than the model's largest error on unseen robots
    (it caught 15 of 17 stuck runs of the data, docs/TECHNICAL_REPORT.md 6.9)."""
    error = (prediction.get("expected_error") or {"max_abs": 0.1})["max_abs"]
    return height < prediction["height"] * (1.0 - error)


def tolerance_check(result: dict, length_tolerance: float = 0.5e-3, angle_tolerance_deg: float = 1.0,
                    samples: int = 50) -> dict:
    """Manufacturing errors on the optimized leg (linkjump/robustness.py): the
    built legs are judged by the original design rules (not the margins).
    Every corner of the tolerance box is checked, plus `samples` random legs."""
    from .robustness import monte_carlo, worst_case
    from .study import make_problem

    record = result["record"]
    problem = make_problem(result["config"], {k: v for k, v in record.items() if k != "limits"})
    angle = np.radians(angle_tolerance_deg)
    corners = worst_case(problem, record["values"], length_tolerance, angle)
    sampled = monte_carlo(problem, record["values"], samples, length_tolerance, angle)
    broken = {name: entry["corners_broken"] for name, entry in corners["limits"].items()
              if entry.get("corners_broken")}
    return {"length_tolerance": length_tolerance, "angle_tolerance_deg": angle_tolerance_deg,
            "corners": corners["corners"], "corners_breaking_a_limit": corners["corners_breaking_a_limit"],
            "unbuildable_corners": corners["unbuildable_corners"], "broken_limits": broken,
            "height_worst_corner": corners["height_worst_corner"],
            "samples": samples, "samples_within_limits": sampled["within_limits"],
            "height_min": sampled["min"], "height_mean": sampled["mean"],
            "passes": corners["corners_breaking_a_limit"] == 0 and corners["unbuildable_corners"] == 0}


# ---- inverse design: target height -> motor -> leg ------------------------------
def load_catalog(path: Path = CATALOG_FILE) -> list[dict]:
    return json.loads(Path(path).read_text(encoding="utf-8"))["motors"]


def screen_motors(target: float, body_mass: float, size_scale: float, catalog: list[dict],
                  model: PhysicsModel | None = None, robust: bool = False) -> list[dict]:
    """Surrogate prediction for every motor of the catalog, its mass added to
    the body. A motor *passes* if the prediction stays above the target even
    when it is too optimistic by the largest error seen on unseen robots
    (and, for a robust design, after the loss of ROBUST_PENALTY).
    Sorted: passing motors first, lightest first, then those inside the data
    of the surrogate, then highest jump."""
    if model is None:
        model = load_physics_model(MODEL_FILE) if MODEL_FILE.exists() else PhysicsModel()
    rows = []
    for motor in catalog:
        robot = Robot(motor["stall_torque"], motor["no_load_speed"], body_mass + motor["mass"], size_scale)
        prediction = predict(robot, model)
        error = (prediction["expected_error"] or {"max_abs": 0.1})["max_abs"]
        expected = prediction["height"] * (ROBUST_PENALTY if robust else 1.0)
        rows.append({"motor": motor, "robot": robot, "prediction": prediction, "safety": error,
                     "expected": expected, "lowest": expected * (1.0 - error),
                     "passes": expected * (1.0 - error) >= target})
    rows.sort(key=lambda r: (not r["passes"], r["motor"]["mass"], bool(r["prediction"]["outside_data"]),
                             -r["prediction"]["height"]))
    return rows


def design_for_target(target: float, body_mass: float, size_scale: float = 1.0,
                      catalog: list[dict] | None = None, robust: bool = True,
                      length_tolerance: float = 0.5e-3, angle_tolerance_deg: float = 1.0,
                      max_candidates: int = 3, workers: int | None = None, optimizer: dict = OPTIMIZER,
                      progress=None, log=print) -> dict:
    """Screen the catalog with the surrogate, optimize the leg for the
    lightest motor that passes, and check it against manufacturing errors.
    If the leg misses the target, the next passing motor is tried. If it
    reaches the target but breaks a design rule at some corner of the
    tolerance box, it is designed again: with margins on every rule if it had
    none, else with the next motor. At most `max_candidates` motors are tried.
    If no leg is both high enough and buildable, the first leg that reached
    the target is returned, marked as not buildable."""
    import time

    catalog = catalog if catalog is not None else load_catalog()
    start = time.perf_counter()
    rows = screen_motors(target, body_mass, size_scale, catalog, robust=robust)
    screen_time = time.perf_counter() - start
    passing = [r for r in rows if r["passes"]]
    log(f"screened {len(rows)} motors in {1000 * screen_time:.0f} ms: {len(passing)} predicted to reach "
        f"{1000 * target:.0f} mm")
    outcome = {"target": target, "body_mass": body_mass, "size_scale": size_scale, "screen": rows,
               "screen_time": screen_time, "tried": [], "motor": None, "result": None}
    attempts = [(row, robust) for row in passing[:max_candidates]]
    fallback = None
    while attempts:
        row, margins = attempts.pop(0)
        log(f"optimizing the leg for motor {row['motor']['name']}" + (" with margins" if margins else "") + " ...")
        result = optimize_leg(row["robot"], robust=margins, workers=workers, optimizer=optimizer,
                              progress=progress)
        record = result["record"]
        height = record["metrics"]["height"] if record["feasible"] else 0.0
        tried = {"motor": row["motor"], "robust": margins, "predicted": row["expected"], "height": height,
                 "elapsed": record["elapsed"], "runs": record["runs"], "buildable": None}
        outcome["tried"].append(tried)
        log(f"  optimized jump {1000 * height:.1f} mm (predicted {1000 * row['expected']:.1f} mm)")
        if height < target:
            continue
        result["motor"] = row["motor"]
        log("checking manufacturing errors ...")
        result["tolerance"] = tolerance_check(result, length_tolerance, angle_tolerance_deg)
        tried["buildable"] = result["tolerance"]["passes"]
        found = {**outcome, "motor": row["motor"], "robot": row["robot"], "prediction": row["prediction"],
                 "result": result}
        if tried["buildable"]:
            return found
        fallback = fallback or found
        if not margins:
            log("  breaks a design rule within the tolerances: designing it again with margins")
            attempts.insert(0, (row, True))
        else:
            log("  breaks a design rule within the tolerances: trying the next motor")
    if fallback is not None:
        log("no leg is both high enough and buildable; the first leg that reached the target is shown")
        return {**fallback, "tried": outcome["tried"]}
    return outcome


def format_value(name: str, value: float) -> str:
    """A design variable with its unit: lengths in mm, angles in degrees."""
    if name.startswith("branch"):
        return f"{int(value):8d}"
    if name.startswith(("crank_start", "crank_travel", "spring_preload")):
        return f"{np.degrees(value):8.1f} deg"
    if name == "spring_stiffness":
        return f"{value:8.3f} N m/rad"
    return f"{1000 * value:8.1f} mm"


def report(robot: Robot, prediction: dict, result: dict | None = None) -> str:
    w, h = robot.box_mm
    lines = [f"Robot: motor {robot.stall_torque:g} N m / {robot.no_load_speed:g} rad/s "
             f"(peak power {prediction['peak_power']:.1f} W), body {robot.trunk_mass:g} kg, "
             f"leg box {w:.0f} x {h:.0f} mm",
             "",
             "Prediction (physics-based surrogate, instant):",
             f"  jump height             {1000 * prediction['height']:6.1f} mm"
             + (f"   (unseen robots: mean error {100 * prediction['expected_error']['mean_abs']:.1f} %, "
                f"largest {100 * prediction['expected_error']['max_abs']:.1f} %)"
                if prediction.get("expected_error") else ""),
             f"  stroke                  {1000 * prediction['stroke']:6.1f} mm",
             f"  leverage at take-off    {1000 * prediction['takeoff_leverage']:6.1f} mm/rad",
             f"  power limit (any leg)   {1000 * prediction['power_limited_height']:6.1f} mm"]
    if prediction["outside_data"]:
        lines.append(f"  WARNING: {', '.join(prediction['outside_data'])} outside the fitted range; "
                     "the prediction is an extrapolation.")
    if result is not None:
        record = result["record"]
        lines += ["", "Optimized four-bar:",
                  f"  {record['n_evaluations']} designs simulated in {record['elapsed']:.0f} s"]
        if record["feasible"]:
            m = record["metrics"]
            error = (prediction["height"] - m["height"]) / m["height"]
            lines += [f"  jump height             {1000 * m['height']:6.1f} mm",
                      f"  prediction was          {1000 * prediction['height']:6.1f} mm ({100 * error:+.1f} %)",
                      f"  stroke                  {1000 * m['stance_rise']:6.1f} mm",
                      f"  share of the ideal      {100 * m['fraction_of_ideal']:6.1f} %",
                      f"  limits it rests on      {', '.join(m['active_limits']) or 'none'}",
                      "  design:"]
            lines += [f"    {k:16s} {format_value(k, v)}" for k, v in record["values"].items()]
        else:
            lines.append(f"  no feasible design found; limits still violated: {', '.join(record['reasons'])}")
    return "\n".join(lines)


def tolerance_lines(check: dict) -> list[str]:
    lines = [f"Manufacturing errors (+-{1000 * check['length_tolerance']:g} mm, "
             f"+-{check['angle_tolerance_deg']:g} deg), judged by the original design rules:",
             f"  corners of the tolerance box breaking a rule  {check['corners_breaking_a_limit']} of "
             f"{check['corners']}" + (f" ({', '.join(f'{k}: {v}' for k, v in check['broken_limits'].items())})"
                                      if check["broken_limits"] else ""),
             f"  random built legs within the rules            {check['samples_within_limits']} of {check['samples']}",
             f"  jump of the built legs                        {1000 * check['height_min']:.1f} mm lowest, "
             f"{1000 * check['height_mean']:.1f} mm mean",
             "  => " + ("buildable: every corner meets every rule" if check["passes"]
                        else "NOT safe to build as drawn: use the margins (--robust) or tighter tolerances")]
    return lines


def report_inverse(outcome: dict) -> str:
    rows = outcome["screen"]
    lines = [f"Target: {1000 * outcome['target']:.0f} mm with a {outcome['body_mass']:g} kg body (without motor), "
             f"leg box {150 * outcome['size_scale']:.0f} x {300 * outcome['size_scale']:.0f} mm", "",
             f"1. Screening with the surrogate: {len(rows)} motors in {1000 * outcome['screen_time']:.0f} ms "
             f"(one optimization takes about a minute)",
             "   motor       motor mass  robot mass  predicted jump  lowest (largest error)  passes"]
    for row in rows[:8]:
        m = row["motor"]
        lines.append(f"   {m['name']:10s} {m['mass']:8.2f} kg {row['robot'].trunk_mass:8.2f} kg "
                     f"{1000 * row['expected']:11.1f} mm {1000 * row['lowest']:15.1f} mm"
                     f"{'':9s}{'yes' if row['passes'] else 'no'}")
    if len(rows) > 8:
        lines.append(f"   ... {len(rows) - 8} more")
    lines += ["", "2. Optimization of the leg:"]
    for tried in outcome["tried"]:
        check = {True: ", buildable", False: ", breaks a rule within the tolerances"}.get(tried.get("buildable"), "")
        lines.append(f"   motor {tried['motor']['name']}" + (" with margins" if tried.get("robust") else "")
                     + f": optimized jump {1000 * tried['height']:.1f} mm "
                     f"(predicted {1000 * tried['predicted']:.1f} mm), {len(tried['runs'])} runs, "
                     f"{tried['elapsed']:.0f} s{check}")
        lines += [f"     seed {run['seed']}: {1000 * run['height']:.1f} mm" for run in tried["runs"]]
    if outcome["result"] is None:
        lines.append("   no motor of the catalog reaches the target: lower the target, a lighter body or a "
                     "larger leg, or add stronger motors to configs/motors.json")
        return "\n".join(lines)
    record = outcome["result"]["record"]
    m = record["metrics"]
    lines += ["", f"3. Result: motor {outcome['motor']['name']} ({outcome['motor']['stall_torque']:g} N m, "
                  f"{outcome['motor']['no_load_speed']:g} rad/s, {outcome['motor']['mass']:g} kg), "
                  f"jump {1000 * m['height']:.1f} mm"
                  + (" (with margins on every design rule)" if record.get("robust") else ""),
              f"   stroke {1000 * m['stance_rise']:.0f} mm, {100 * m['fraction_of_ideal']:.1f} % of the "
              f"point-mass benchmark for this stroke; limits it rests on: {', '.join(m['active_limits'])}",
              "   design:"]
    lines += [f"     {k:16s} {format_value(k, v)}" for k, v in record["values"].items()]
    lines += [""] + ["4. " + line if i == 0 else line for i, line in
                     enumerate(tolerance_lines(outcome["result"]["tolerance"]))]
    return "\n".join(lines)


def save(result: dict, prediction: dict, output: Path, animation: bool = True) -> list[Path]:
    """design.json (enough to rebuild and re-simulate the leg), leg.png and
    jump.gif in `output`."""
    import matplotlib.pyplot as plt

    from .animate import save_animation
    from .plots import PALETTE

    output.mkdir(parents=True, exist_ok=True)
    record = result["record"]
    data = {"record": record, "prediction": dict(prediction or {}),
            **{key: result[key] for key in ("motor", "tolerance") if key in result}}
    paths = [output / "design.json"]
    paths[0].write_text(json.dumps(data, indent=2), encoding="utf-8")
    if not record["feasible"]:
        return paths
    evaluation = result["evaluation"]
    fig = draw_design(evaluation, PALETTE[1])
    fig.savefig(output / "leg.png", dpi=150)
    plt.close(fig)
    paths.append(output / "leg.png")
    if animation:
        summary = {"config": result["config"], "records": [record]}
        paths.append(save_animation(summary, output / "jump.gif"))
    return paths


def draw_design(evaluation, color: str, fig=None):
    """The leg at the start of the push (faint) and at take-off. Draws into
    `fig` (the window of linkjump.app) or a new figure."""
    import matplotlib.pyplot as plt

    from .plots import _leg_axes, draw_leg
    trajectory = evaluation.jump.trajectory
    leg = evaluation.leg
    points = np.concatenate([[p.position(q) for p in leg.joints] for q in (trajectory.q[0], trajectory.q[-1])])
    half_width = float(np.max(np.abs(points[:, 0]))) + 0.03
    top = float(np.max(points[:, 1])) + 0.03
    if fig is None:
        fig = plt.figure(figsize=(3.6, 4.2))
    ax = fig.add_subplot(111)
    _leg_axes(ax, half_width, top)
    draw_leg(ax, leg, trajectory.q[0], color, alpha=0.3)
    draw_leg(ax, leg, trajectory.q[-1], color)
    ax.set_ylabel("height above ground [m]")
    ax.set_title(f"jump {1000 * evaluation.jump.height:.1f} mm\n(faint: crouch, solid: take-off)", fontsize=9)
    fig.tight_layout()
    return fig


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    inverse = parser.add_argument_group("inverse design (choose the motor)")
    inverse.add_argument("--target", type=float, default=None, help="jump height to reach [mm]")
    inverse.add_argument("--body-mass", type=float, default=0.85, help="mass of the body without motor [kg]")
    inverse.add_argument("--catalog", default=str(CATALOG_FILE), help="motor catalog (JSON)")
    forward = parser.add_argument_group("forward design (given motor)")
    forward.add_argument("--stall-torque", type=float, default=2.0, help="motor stall torque [N m]")
    forward.add_argument("--no-load-speed", type=float, default=20.0, help="motor no-load speed [rad/s]")
    forward.add_argument("--mass", type=float, default=1.0, help="mass of the body with the motor [kg]")
    forward.add_argument("--optimize", action="store_true", help="also optimize the four-bar (about a minute)")
    parser.add_argument("--size", type=float, default=1.0, help="size of the leg (1 = 150 x 300 mm box)")
    parser.add_argument("--robust", action="store_true", help="margins on every design rule against "
                        "manufacturing errors (inverse design: always on unless --no-robust)")
    parser.add_argument("--no-robust", action="store_true")
    parser.add_argument("--length-tolerance", type=float, default=0.5, help="[mm]")
    parser.add_argument("--angle-tolerance", type=float, default=1.0, help="[deg]")
    parser.add_argument("--output", default=None, help="folder for design.json, leg.png, jump.gif")
    parser.add_argument("--workers", type=int, default=None)
    args = parser.parse_args(argv)

    def progress(generation, total, best):
        if generation % 50 == 0 or generation == total:
            state = f"best jump {-1000 * best:.1f} mm" if best <= 0 else "no feasible design yet"
            print(f"     generation {generation}/{total}: {state}", flush=True)

    if args.target is not None:
        if args.target <= 0 or args.body_mass <= 0 or args.size <= 0:
            parser.error("target, body mass and size must be positive")
        outcome = design_for_target(args.target / 1000, args.body_mass, args.size, load_catalog(args.catalog),
                                    robust=not args.no_robust, length_tolerance=args.length_tolerance / 1000,
                                    angle_tolerance_deg=args.angle_tolerance, workers=args.workers,
                                    progress=progress)
        print()
        print(report_inverse(outcome))
        if outcome["result"] is not None and args.output:
            for path in save(outcome["result"], outcome["prediction"], Path(args.output)):
                print(f"written {path}")
        return

    try:
        robot = Robot(args.stall_torque, args.no_load_speed, args.mass, args.size)
    except ValueError as error:
        parser.error(str(error))
    prediction = predict(robot)
    result = None
    if args.optimize:
        result = optimize_leg(robot, robust=args.robust, workers=args.workers, progress=progress)
        if result["record"]["feasible"]:
            result["tolerance"] = tolerance_check(result, args.length_tolerance / 1000, args.angle_tolerance)
    print(report(robot, prediction, result))
    if result is not None and "tolerance" in result:
        print()
        print("\n".join(tolerance_lines(result["tolerance"])))
    if result is not None and args.output:
        for path in save(result, prediction, Path(args.output)):
            print(f"written {path}")


if __name__ == "__main__":
    main()
