"""The design study: optimize every case in a configuration file and compare.

Run it with

    python -m linkjump.study --config configs/default.json

Output (in the `--output` folder, default `results/`):

    designs/<case>.json   best design of each case, with its metrics
    summary.json          everything in one machine-readable file
    summary.md            the comparison table and the verification checks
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
from .legs import LegParameters
from .optimize import optimize
from .problem import DesignProblem, Evaluation

TIGHT_RTOL = 1e-10


def _print(message: str) -> None:
    print(message, flush=True)   # progress should show up immediately, also in a log file


# ---- configuration ---------------------------------------------------------
def load_config(path: str | Path) -> dict:
    with open(path, encoding="utf-8") as file:
        return json.load(file)


def leg_parameters(config: dict) -> LegParameters:
    return LegParameters(**config.get("parameters", {}))


def design_limits(config: dict, case: dict) -> DesignLimits:
    settings = dict(config.get("limits", {}))
    if "box" in settings:
        settings["box"] = tuple(settings["box"])
    return DesignLimits(**settings, exempt=tuple(case.get("exempt", ())))


def make_problem(config: dict, case: dict) -> DesignProblem:
    return DesignProblem(
        case["topology"],
        objective=case.get("objective", "jump"),
        spring=case.get("spring", False),
        params=leg_parameters(config),
        limits=design_limits(config, case),
        rtol=config.get("optimizer", {}).get("rtol", 1e-8),
    )


def evaluate_record(config: dict, record: dict, rtol: float = TIGHT_RTOL) -> Evaluation:
    """Rebuild and re-simulate a saved design. This is what makes the saved
    results reproducible: a design file plus the configuration is enough."""
    problem = make_problem(config, record)
    return problem.evaluate(problem.encode(record["values"]), simulate=True, rtol=rtol)


# ---- one case --------------------------------------------------------------
def _metrics(evaluation: Evaluation) -> dict:
    jump = evaluation.jump
    return {
        "height": jump.height,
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


# ---- whole study -----------------------------------------------------------
def run_study(config: dict, output_dir: str | Path, workers: int | None = None, log=_print) -> dict:
    output_dir = Path(output_dir)
    (output_dir / "designs").mkdir(parents=True, exist_ok=True)
    workers = workers or max(1, (os.cpu_count() or 2) - 2)

    start = time.perf_counter()
    records = []
    for case in config["cases"]:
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

    summary = {
        "config": config,
        "parameters": dataclasses.asdict(leg_parameters(config)),
        "workers": workers,
        "total_elapsed": time.perf_counter() - start,
        "records": records,
    }
    with open(output_dir / "summary.json", "w", encoding="utf-8") as file:
        json.dump(summary, file, indent=2)
    (output_dir / "summary.md").write_text(summary_markdown(summary), encoding="utf-8")
    log(f"total time {summary['total_elapsed']:.1f} s with {workers} workers")
    return summary


def load_summary(output_dir: str | Path) -> dict:
    with open(Path(output_dir) / "summary.json", encoding="utf-8") as file:
        return json.load(file)


def summary_markdown(summary: dict) -> str:
    lines = [
        "# Design study results",
        "",
        "Jump height is the rise of the centre of mass after the foot leaves the ground.",
        "",
        "| Case | Jump height [mm] | Rise while pushing [mm] | Take-off speed [m/s] | "
        "Stance time [ms] | Peak ground force [N] | Motor work [J] | "
        "Static force, start / smallest [N] | Stance ends by |",
        "|---|---|---|---|---|---|---|---|---|",
    ]
    for record in summary["records"]:
        if not record["feasible"]:
            lines.append(f"| {record['label']} | no feasible design "
                         f"({', '.join(record['reasons'])}) | | | | | | | |")
            continue
        m = record["metrics"]
        lines.append(
            f"| {record['label']} | {1000 * m['height']:.1f} | "
            f"{1000 * m['stance_rise']:.1f} | "
            f"{m['takeoff_velocity']:.3f} | {1000 * m['stance_time']:.1f} | "
            f"{m['peak_ground_force']:.1f} | {m['motor_work']:.3f} | "
            f"{m['start_static_force']:.1f} / {m['min_static_force']:.1f} | {m['end_reason']} |")

    lines += [
        "",
        "## Verification of the optimized designs",
        "",
        "| Case | Seeds feasible | Spread between seeds | Change with 100x tighter tolerance | "
        "Energy balance error / motor work | Evaluations | Time [s] |",
        "|---|---|---|---|---|---|---|",
    ]
    for record in summary["records"]:
        if "seeds" not in record or not record["feasible"]:
            continue
        m = record["metrics"]
        lines.append(
            f"| {record['label']} | {record['n_feasible_seeds']} of {len(record['seeds'])} | "
            f"{100 * record['seed_spread']:.2f} % | {100 * record['tolerance_check']:.1e} % | "
            f"{m['energy_error'] / m['motor_work']:.1e} | {record['n_evaluations']} | "
            f"{record['elapsed']:.0f} |")
    lines += ["", f"Total computation time: {summary['total_elapsed']:.0f} s "
                  f"on {summary['workers']} worker processes.", ""]
    return "\n".join(lines)


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--config", default="configs/default.json")
    parser.add_argument("--output", default="results")
    parser.add_argument("--workers", type=int, default=None,
                        help="parallel processes (default: CPU count minus 2)")
    parser.add_argument("--figures-only", action="store_true",
                        help="skip the optimization and redraw from <output>/summary.json")
    parser.add_argument("--no-figures", action="store_true")
    args = parser.parse_args(argv)

    if args.figures_only:
        summary = load_summary(args.output)
    else:
        summary = run_study(load_config(args.config), args.output, args.workers)
    if not args.no_figures:
        from .animate import save_animation
        from .plots import save_all_figures

        save_all_figures(summary, args.output)
        save_animation(summary, Path(args.output) / "jump.gif")
        print(f"figures written to {Path(args.output) / 'figures'}")


if __name__ == "__main__":
    main()
