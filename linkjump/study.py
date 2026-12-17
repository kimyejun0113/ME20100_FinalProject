"""The design study: optimize every case in a configuration file and compare.

Run it with

    python -m linkjump.study --config configs/default.json

Output (in the `--output` folder, default `results/`):

    designs/<case>.json   best design of each case, with its metrics
    summary.json          everything in one machine-readable file
    summary.md            all tables (written by linkjump.summary)
    figures/*.png, jump.gif   (written by linkjump.plots / linkjump.animate)

Every case is optimized once per seed. The best seed is kept, re-simulated
with a 100 times tighter integrator tolerance, and the difference is reported.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import os
import time
from pathlib import Path

import numpy as np

from .feasibility import DesignLimits
from .jump import simulate_jump
from .legs import LegParameters, build_leg
from .optimize import optimize
from .problem import DesignProblem, Evaluation
from .robustness import monte_carlo, robustness_settings, sensitivities, worst_case
from .summary import summary_markdown
from .theory import PointMassRobot, jump_height

TIGHT_RTOL = 1e-10
NEAR_BEST = 0.01   # a seed within 1 % of the best seed counts as having found the same optimum


def _print(message: str) -> None:
    print(message, flush=True)   # progress should show up immediately, also in a log file


# ---- configuration ---------------------------------------------------------
def load_config(path: str | Path) -> dict:
    with open(path, encoding="utf-8") as file:
        return json.load(file)


def leg_parameters(config: dict, case: dict | None = None) -> LegParameters:
    """Given parameters; a case may override some of them ("parameters")."""
    return LegParameters(**{**config.get("parameters", {}), **(case or {}).get("parameters", {})})


def design_limits(config: dict, case: dict) -> DesignLimits:
    """Limits of a case. A case may override single limits ("limits"). A case
    with "size_scale" gets a box scaled by that factor."""
    settings = {**config.get("limits", {}), **case.get("limits", {})}
    scale = case.get("size_scale", 1.0)
    if "box" in settings:
        settings["box"] = tuple(scale * value for value in settings["box"])
    return DesignLimits(**settings, exempt=tuple(case.get("exempt", ())))


def make_problem(config: dict, case: dict) -> DesignProblem:
    return DesignProblem(
        case["topology"],
        objective=case.get("objective", "jump"),
        spring=case.get("spring", False),
        params=leg_parameters(config, case),
        limits=design_limits(config, case),
        rtol=config.get("optimizer", {}).get("rtol", 1e-8),
        size_scale=case.get("size_scale", 1.0),
    )


def evaluate_record(config: dict, record: dict, rtol: float = TIGHT_RTOL) -> Evaluation:
    """Rebuild and re-simulate a saved design. This is what makes the saved
    results reproducible: a design file plus the configuration is enough."""
    problem = make_problem(config, record)
    return problem.evaluate(problem.encode(record["values"]), simulate=True, rtol=rtol)


# ---- one case --------------------------------------------------------------
def theory_metrics(evaluation: Evaluation) -> dict:
    """Yardsticks for a simulated design (linkjump/theory.py), for a point
    mass equal to the robot's total mass and the stroke the design really used."""
    leg, jump = evaluation.leg, evaluation.jump
    mass = leg.model.total_mass()
    robot = PointMassRobot.from_parameters(leg.params, mass)
    stroke = max(jump.stance_rise, 0.0)
    ratio, constant_speed = robot.best_constant_ratio(stroke)
    ideal = robot.ideal_height(stroke)
    leverage = evaluation.feasibility.sweep.leverage
    return {
        "total_mass": mass,
        "power_limited_height": robot.power_limited_height,
        "ideal_height": ideal,
        "constant_ratio_height": jump_height(constant_speed, robot.gravity),
        "constant_ratio": ratio,
        "fraction_of_ideal": jump.height / ideal if ideal > 0 else 0.0,
        "leverage_start": float(leverage[0]),
        "leverage_end": float(leverage[-1]),
        "leverage_mean": float(stroke / abs(leg.crank_end - leg.crank_start)),
    }


def height_with_motor(evaluation: Evaluation, brakes: bool) -> float:
    """Jump height of the same design with a motor that brakes above its
    no-load speed, or one that free-wheels there (a check of that modelling
    assumption, whichever the design was optimized for)."""
    leg = evaluation.leg
    if leg.params.motor_brakes == brakes:
        return evaluation.jump.height
    params = dataclasses.replace(leg.params, motor_brakes=brakes)
    return simulate_jump(build_leg(leg.topology, leg.values, params), rtol=TIGHT_RTOL).height


def _metrics(evaluation: Evaluation) -> dict:
    jump = evaluation.jump
    feasibility = evaluation.feasibility
    extra = {}
    if evaluation.leg.spring is not None:
        spring, model, q = evaluation.leg.spring, evaluation.leg.model, jump.trajectory.q
        extra = {"spring_energy_start": spring.potential_energy(model, q[0]),
                 "spring_energy_end": spring.potential_energy(model, q[-1])}
    return {
        **theory_metrics(evaluation),
        **extra,
        "margins": feasibility.margins,
        "active_limits": feasibility.active(),
        "max_holding_torque": feasibility.max_holding_torque,
        "height": jump.height,
        "height_free_wheeling_motor": height_with_motor(evaluation, brakes=False),
        "height_braking_motor": height_with_motor(evaluation, brakes=True),
        "max_motor_speed": float(np.max(evaluation.leg.drive_direction
                                        * jump.trajectory.v[:, 3 * evaluation.leg.crank.index + 2])),
        "stance_rise": jump.stance_rise,
        "apex_rise": jump.apex_rise,
        "takeoff_velocity": jump.takeoff_velocity,
        "stance_time": jump.stance_time,
        "end_reason": jump.end_reason,
        "peak_ground_force": jump.peak_ground_force,
        "motor_work": jump.motor_work,
        "energy_error": jump.energy_error,
        "min_static_force": evaluation.min_static_force,
        "start_static_force": evaluation.start_static_force,
        "holding_torque": evaluation.feasibility.holding_torque,
    }


def _record(case: dict, values: dict, evaluation: Evaluation) -> dict:
    return {
        "name": case["name"],
        "label": case.get("label", case["name"]),
        "topology": case["topology"],
        "objective": case.get("objective", "jump"),
        "spring": case.get("spring", False),
        "exempt": list(case.get("exempt", ())),
        "group": case.get("group", "main"),
        "size_scale": case.get("size_scale", 1.0),
        **{key: case[key] for key in ("parameters", "limits") if key in case},
        "values": values,
        "feasible": evaluation.feasible,
        "reasons": evaluation.reasons,
        "metrics": _metrics(evaluation) if evaluation.feasible else None,
    }


def run_case(config: dict, case: dict, workers: int, log=_print) -> list[dict]:
    """Optimize one case with every seed. Returns the record of the best
    design, followed by the record of the first feasible design if the case
    asks for it with "keep_first_feasible"."""
    settings = config.get("optimizer", {})
    problem = make_problem(config, case)
    seeds = case.get("seeds", settings.get("seeds", [0]))
    runs, seed_summaries = [], []
    for seed in seeds:
        run = optimize(
            problem, seed=seed, workers=workers,
            population=case.get("population", settings.get("population", 15)),
            max_generations=case.get("max_generations", settings.get("max_generations", 200)),
            tolerance=settings.get("tolerance", 1e-6),
            zoom_stages=case.get("zoom_stages", settings.get("zoom_stages", 0)),
            zoom_generations=settings.get("zoom_generations", 100),
            zoom_factor=settings.get("zoom_factor", 0.3),
        )
        runs.append(run)
        seed_summaries.append({
            "seed": seed, "cost": run.cost, "feasible": run.feasible,
            "n_evaluations": run.n_evaluations, "n_generations": run.n_generations,
            "elapsed": run.elapsed, "history": run.history,
            "first_feasible_generation": run.first_feasible_generation,
        })
        log(f"  seed {seed}: cost {run.cost:+.5f}  feasible {run.feasible}  "
            f"{run.n_evaluations} evaluations  {run.elapsed:.1f} s")

    best = min(runs, key=lambda run: run.cost)
    loose = problem.evaluate(best.x, simulate=True)
    tight = problem.evaluate(best.x, simulate=True, rtol=TIGHT_RTOL)
    record = _record(case, best.values, tight)
    record["seeds"] = seed_summaries
    record["best_seed"] = best.seed
    record["elapsed"] = sum(run.elapsed for run in runs)
    record["n_evaluations"] = sum(run.n_evaluations for run in runs)
    if tight.feasible:
        feasible_costs = [run.cost for run in runs if run.feasible]
        record["seed_spread"] = (max(feasible_costs) - min(feasible_costs)) / abs(min(feasible_costs))
        record["n_feasible_seeds"] = len(feasible_costs)
        best_cost = min(feasible_costs)
        record["n_seeds_near_best"] = sum(cost <= best_cost * (1 - NEAR_BEST) for cost in feasible_costs)
        record["tolerance_check"] = abs(loose.jump.height - tight.jump.height) / abs(tight.jump.height)
    records = [record]

    first_name = case.get("keep_first_feasible")
    if first_name and best.first_feasible_x is not None:
        first_case = {**case, "name": first_name,
                      "label": case.get("first_feasible_label", first_name)}
        first = problem.evaluate(best.first_feasible_x, simulate=True, rtol=TIGHT_RTOL)
        first_record = _record(first_case, problem.decode(best.first_feasible_x), first)
        first_record["derived_from"] = case["name"]
        first_record["generation"] = best.first_feasible_generation
        records.append(first_record)
    return records


# ---- manufacturing errors ----------------------------------------------------
def robustness_metrics(config: dict, record: dict) -> dict:
    """Sensitivities and Monte Carlo spread of a saved design
    (linkjump/robustness.py). The built legs are checked against the limits
    of the problem as stated in the configuration, without the case's own
    "limits" overrides: a design optimized with a safety margin (say a 35 deg
    transmission limit) is judged by whether it still meets the real rule."""
    settings = robustness_settings(config)
    base = {key: value for key, value in record.items() if key != "limits"}
    problem = make_problem(config, base)
    start = time.perf_counter()
    result = monte_carlo(problem, record["values"], samples=settings["samples"],
                         length_tolerance=settings["length_tolerance"],
                         angle_tolerance=np.radians(settings["angle_tolerance_deg"]),
                         seed=settings["seed"])
    result["sensitivities"] = sensitivities(problem, record["values"])
    result["worst_case"] = worst_case(problem, record["values"],
                                      length_tolerance=settings["length_tolerance"],
                                      angle_tolerance=np.radians(settings["angle_tolerance_deg"]))
    result["elapsed"] = time.perf_counter() - start
    return result


def add_robustness(summary: dict, log=_print) -> dict:
    names = robustness_settings(summary["config"])["cases"]
    for record in summary["records"]:
        if record["name"] in names and record["feasible"]:
            record["robustness"] = robustness_metrics(summary["config"], record)
            log(f"  manufacturing errors: {record['name']}")
    return summary


# ---- whole study -----------------------------------------------------------
def run_study(config: dict, output_dir: str | Path, workers: int | None = None, log=_print,
              only: list[str] | None = None) -> dict:
    """Optimize every case of `config`. With `only`, optimize just those cases
    and merge them into the summary already in `output_dir` (the other cases
    are kept as they are, and their computation time is added)."""
    output_dir = Path(output_dir)
    (output_dir / "designs").mkdir(parents=True, exist_ok=True)
    workers = workers or max(1, (os.cpu_count() or 2) - 2)
    cases = config["cases"]
    previous = None
    if only is not None:
        unknown = set(only) - {case["name"] for case in cases}
        if unknown:
            raise KeyError(f"no such cases in the configuration: {sorted(unknown)}")
        cases = [case for case in cases if case["name"] in only]
        if (output_dir / "summary.json").exists():
            previous = load_summary(output_dir)

    start = time.perf_counter()
    records = []
    for case in cases:
        log(f"[{case['name']}] {case['topology']}, objective {case.get('objective', 'jump')}"
            f"{', with spring' if case.get('spring') else ''}")
        for record in run_case(config, case, workers, log):
            records.append(record)
            with open(output_dir / "designs" / f"{record['name']}.json", "w", encoding="utf-8") as file:
                json.dump(record, file, indent=2)
            if record["feasible"]:
                log(f"  -> {record['name']}: jump height {1000 * record['metrics']['height']:.1f} mm")
            else:
                log(f"  -> {record['name']}: no feasible design found; "
                    f"limits still violated: {', '.join(record['reasons'])}")

    elapsed = time.perf_counter() - start
    if previous is not None:
        new = {record["name"] for record in records}
        order = {case["name"]: k for k, case in enumerate(config["cases"])}
        records = sorted([r for r in previous["records"] if r["name"] not in new] + records,
                         key=lambda r: order.get(r.get("derived_from", r["name"]), len(order)))
        # The time of the replaced cases is taken out, that of the new runs added.
        replaced = sum(r.get("elapsed", 0.0) for r in previous["records"] if r["name"] in new)
        elapsed += previous["total_elapsed"] - replaced
        for record in records:   # robustness is recomputed below for all listed cases
            record.pop("robustness", None)
    summary = {
        "config": config,
        "parameters": dataclasses.asdict(leg_parameters(config)),
        "workers": workers,
        "total_elapsed": elapsed,
        "records": records,
    }
    add_robustness(summary, log)
    with open(output_dir / "summary.json", "w", encoding="utf-8") as file:
        json.dump(summary, file, indent=2)
    (output_dir / "summary.md").write_text(summary_markdown(summary), encoding="utf-8")
    log(f"total time {summary['total_elapsed']:.1f} s with {workers} workers")
    return summary


def load_summary(output_dir: str | Path) -> dict:
    with open(Path(output_dir) / "summary.json", encoding="utf-8") as file:
        return json.load(file)


def refresh_metrics(summary: dict, log=_print) -> dict:
    """Re-simulate every saved design and recompute its metrics with the
    current code (the optimizer history is kept). Used after the analysis code
    changed, without optimizing again."""
    for record in summary["records"]:
        evaluation = evaluate_record(summary["config"], record)
        record["feasible"] = evaluation.feasible
        record["reasons"] = evaluation.reasons
        record["metrics"] = _metrics(evaluation) if evaluation.feasible else None
        record.setdefault("group", "main")
        record.setdefault("size_scale", 1.0)
        if "seeds" in record and record["feasible"]:
            costs = [seed["cost"] for seed in record["seeds"] if seed["feasible"]]
            record["n_seeds_near_best"] = sum(c <= min(costs) * (1 - NEAR_BEST) for c in costs)
        log(f"  refreshed {record['name']}")
    return add_robustness(summary, log)


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--config", default="configs/default.json")
    parser.add_argument("--output", default="results")
    parser.add_argument("--workers", type=int, default=None,
                        help="parallel processes (default: CPU count minus 2)")
    parser.add_argument("--figures-only", action="store_true",
                        help="skip the optimization and redraw from <output>/summary.json")
    parser.add_argument("--refresh", action="store_true",
                        help="with --figures-only: re-simulate the saved designs and rewrite "
                             "summary.json / summary.md with the current analysis code")
    parser.add_argument("--cases", default=None,
                        help="comma-separated case names: optimize only these and merge them "
                             "into the summary already in --output")
    parser.add_argument("--no-figures", action="store_true")
    args = parser.parse_args(argv)

    if args.figures_only:
        summary = load_summary(args.output)
        if args.refresh:
            summary = refresh_metrics(summary)
            with open(Path(args.output) / "summary.json", "w", encoding="utf-8") as file:
                json.dump(summary, file, indent=2)
            (Path(args.output) / "summary.md").write_text(summary_markdown(summary), encoding="utf-8")
    else:
        only = args.cases.split(",") if args.cases else None
        summary = run_study(load_config(args.config), args.output, args.workers, only=only)
    if not args.no_figures:
        from .animate import save_animation
        from .plots import save_all_figures

        save_all_figures(summary, args.output)
        save_animation(summary, Path(args.output) / "jump.gif")
        print(f"figures written to {Path(args.output) / 'figures'}")


if __name__ == "__main__":
    main()
