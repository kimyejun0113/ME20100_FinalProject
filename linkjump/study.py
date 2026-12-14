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
from .theory import PointMassRobot, jump_height

TIGHT_RTOL = 1e-10
NEAR_BEST = 0.01   # a seed within 1 % of the best seed counts as having found the same optimum


def _print(message: str) -> None:
    print(message, flush=True)   # progress should show up immediately, also in a log file


# ---- configuration ---------------------------------------------------------
def load_config(path: str | Path) -> dict:
    with open(path, encoding="utf-8") as file:
        return json.load(file)


def leg_parameters(config: dict) -> LegParameters:
    return LegParameters(**config.get("parameters", {}))


def design_limits(config: dict, case: dict) -> DesignLimits:
    """Limits of a case. A case with "size_scale" gets a box scaled by that
    factor (the other limits stay as they are)."""
    settings = dict(config.get("limits", {}))
    scale = case.get("size_scale", 1.0)
    if "box" in settings:
        settings["box"] = tuple(scale * value for value in settings["box"])
    return DesignLimits(**settings, exempt=tuple(case.get("exempt", ())))


def make_problem(config: dict, case: dict) -> DesignProblem:
    return DesignProblem(
        case["topology"],
        objective=case.get("objective", "jump"),
        spring=case.get("spring", False),
        params=leg_parameters(config),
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


LIMIT_NAMES = {
    "C0_travel": "crank travel", "C2_transmission": "transmission angle", "C3_box": "size box",
    "C4_foot_slide": "foot slide", "C5_extension": "minimum stroke", "C6_ground": "ground",
    "C7_torque": "motor holding torque",
}


def _table(header: list[str], rows: list[list[str]]) -> list[str]:
    return ["| " + " | ".join(header) + " |", "|" + "---|" * len(header),
            *("| " + " | ".join(row) + " |" for row in rows), ""]


def main_records(summary: dict) -> list[dict]:
    return [r for r in summary["records"] if r.get("group", "main") == "main"]


def size_sweep_records(summary: dict) -> list[dict]:
    """Four-bar max-jump designs at every size, smallest first. The main
    four-bar case is the point at size 1."""
    sweep = [r for r in summary["records"] if r.get("group") == "size_sweep"]
    if sweep:
        kind = lambda r: (r["topology"], r["objective"], bool(r.get("spring")), tuple(r.get("exempt", ())))
        sweep += [r for r in main_records(summary)
                  if kind(r) == kind(sweep[0]) and "seeds" in r and r.get("size_scale", 1.0) == 1.0]
    return sorted(sweep, key=lambda r: r.get("size_scale", 1.0))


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
    return summary


def summary_markdown(summary: dict) -> str:
    params = summary["parameters"]
    peak_power = params["stall_torque"] * params["no_load_speed"] / 4
    records = summary["records"]
    main = main_records(summary)
    sweep = size_sweep_records(summary)
    mm = lambda value: f"{1000 * value:.1f}"

    lines = [
        "# Design study results", "",
        f"Motor: stall torque {params['stall_torque']} N m, no-load speed {params['no_load_speed']} rad/s "
        f"(peak power {peak_power:.1f} W). Trunk {params['trunk_mass']} kg, links "
        f"{params['link_density']} kg/m.", "",
        "Jump height = rise of the centre of mass after take-off (= how high the foot clears the ground).", "",
    ]
    infeasible = [r for r in records if not r["feasible"]]
    for record in infeasible:
        lines += [f"* {record['label']}: no feasible design found; limits still violated: "
                  f"{', '.join(record['reasons'])}"]
    if infeasible:
        lines.append("")
    main = [r for r in main if r["feasible"]]
    sweep = [r for r in sweep if r["feasible"]]

    lines += ["## 1. Jump", ""]
    lines += _table(
        ["Case", "Jump height [mm]", "Rise while pushing [mm]", "Take-off speed [m/s]",
         "Push time [ms]", "Motor work [J]", "Peak ground force [N]",
         "Static foot force, start / smallest [N]", "Push ends by"],
        [[r["label"], mm(m["height"]), mm(m["stance_rise"]), f"{m['takeoff_velocity']:.3f}",
          f"{1000 * m['stance_time']:.0f}", f"{m['motor_work']:.3f}", f"{m['peak_ground_force']:.1f}",
          f"{m['start_static_force']:.1f} / {m['min_static_force']:.1f}", m["end_reason"]]
         for r in main for m in [r["metrics"]]])

    lines += ["## 2. Against the point-mass theory (same mass, same rise while pushing)", "",
              "Ideal: best possible transmission (motor kept at half its no-load speed). "
              "Constant ratio: best gear-and-rack drive. Power limit: no transmission "
              "and no stroke can do better. See linkjump/theory.py.", ""]
    lines += _table(
        ["Case", "Jump height [mm]", "Constant ratio [mm]", "Ideal transmission [mm]",
         "Design / ideal", "Power limit [mm]", "Leverage start / mean / end [mm/rad]"],
        [[r["label"], mm(m["height"]), mm(m["constant_ratio_height"]), mm(m["ideal_height"]),
          ("n/a (spring)" if "spring_energy_start" in m else f"{100 * m['fraction_of_ideal']:.1f} %"),
          mm(m["power_limited_height"]),
          f"{1000 * m['leverage_start']:.1f} / {1000 * m['leverage_mean']:.1f} / "
          f"{1000 * m['leverage_end']:.1f}"]
         for r in main for m in [r["metrics"]]])
    springs = [r for r in main if "spring_energy_start" in r["metrics"]]
    if springs:
        lines += ["Designs with a spring store energy before the jump, so the power limit "
                  "does not apply to them.", ""]
        lines += _table(
            ["Case", "Spring energy at the crouch [J]", "Left at take-off [J]", "Released [J]",
             "Motor work [J]", "Kinetic energy at take-off [J]"],
            [[r["label"], f"{m['spring_energy_start']:.3f}", f"{m['spring_energy_end']:.3f}",
              f"{m['spring_energy_start'] - m['spring_energy_end']:.3f}", f"{m['motor_work']:.3f}",
              f"{0.5 * m['total_mass'] * m['takeoff_velocity'] ** 2:.3f}"]
             for r in springs for m in [r["metrics"]]])

    lines += ["## 3. What stops each design from being better", "",
              "Active limits: less than 2 % room left (margins on the scale of the violations; "
              "0 = exactly at the limit).", ""]
    lines += _table(
        ["Case", "Active limits", "Margins"],
        [[r["label"],
          ", ".join(LIMIT_NAMES.get(n, n) for n in m["active_limits"]) or "none",
          ", ".join(f"{n.split('_')[0]} {v:+.3f}" for n, v in m["margins"].items() if n != "C1_assembly")]
         for r in main + [r for r in sweep if r not in main] for m in [r["metrics"]]])

    if sweep:
        topology = sweep[0]["topology"].replace("_", " ")
        lines += [f"## 4. Size of the leg ({topology}, box and length ranges scaled)", ""]
        lines += _table(
            ["Size scale", "Box [mm]", "Jump height [mm]", "Rise while pushing [mm]",
             "Ideal, same rise [mm]", "Design / ideal", "Power limit [mm]", "Leg mass [kg]"],
            [[f"{r['size_scale']:.2f}",
              f"{1000 * (box[1] - box[0]):.0f} x {1000 * (box[3] - box[2]):.0f}",
              mm(m["height"]), mm(m["stance_rise"]), mm(m["ideal_height"]),
              f"{100 * m['fraction_of_ideal']:.1f} %", mm(m["power_limited_height"]),
              f"{m['total_mass'] - params['trunk_mass']:.3f}"]
             for r in sweep for m in [r["metrics"]]
             for box in [[r["size_scale"] * b for b in summary["config"]["limits"]["box"]]]])

    lines += ["## 5. Verification of the optimized designs", ""]
    lines += _table(
        ["Case", "Seeds within 1 % of the best", "Spread between seeds",
         "Change with 100x tighter tolerance", "Energy balance error / motor work",
         "Evaluations", "Time [s]"],
        [[r["label"], f"{r['n_seeds_near_best']} of {len(r['seeds'])}",
          f"{100 * r['seed_spread']:.2f} %", f"{100 * r['tolerance_check']:.1e} %",
          f"{r['metrics']['energy_error'] / r['metrics']['motor_work']:.1e}",
          f"{r['n_evaluations']}", f"{r['elapsed']:.0f}"]
         for r in main + [r for r in sweep if r not in main] if "seeds" in r])
    lines += [f"Total computation time: {summary['total_elapsed']:.0f} s "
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
    parser.add_argument("--refresh", action="store_true",
                        help="with --figures-only: re-simulate the saved designs and rewrite "
                             "summary.json / summary.md with the current analysis code")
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
        summary = run_study(load_config(args.config), args.output, args.workers)
    if not args.no_figures:
        from .animate import save_animation
        from .plots import save_all_figures

        save_all_figures(summary, args.output)
        save_animation(summary, Path(args.output) / "jump.gif")
        print(f"figures written to {Path(args.output) / 'figures'}")


if __name__ == "__main__":
    main()
