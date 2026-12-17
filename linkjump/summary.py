"""The tables of a design study, as Markdown (results/summary.md).

Everything here reads a finished summary (the dict that `linkjump.study`
writes to summary.json); nothing is simulated or optimized. Kept apart from
study.py so that the bookkeeping of the study and the presentation of its
results can be read and changed separately.
"""

from __future__ import annotations

from .robustness import robustness_settings, sensitivity_per_unit

TOPOLOGY_NAMES = {"single_link": "single link", "fourbar": "four-bar", "sixbar": "six-bar"}

LIMIT_NAMES = {
    "C0_travel": "crank travel", "C2_transmission": "transmission angle", "C3_box": "size box",
    "C4_foot_slide": "foot slide", "C5a_stroke": "minimum stroke", "C5b_leverage": "minimum leverage", "C6_ground": "ground",
    "C7_torque": "motor holding torque", "C8_takeoff": "take-off within 1 s",
}


WORST_CASE_LIMITS = ("C2_transmission", "C3_box", "C4_foot_slide", "C5b_leverage", "C6_ground", "C7_torque")


def _worst_cell(entry: dict | None) -> str:
    """'nominal -> worst unit (k corners broken)' for one limit."""
    if entry is None:
        return "n/a"
    worst = entry.get("all_corners_worst", entry["worst_corner"])
    text = f"{entry['nominal']:+.2f} -> {worst:+.2f} {entry['unit']}"
    if entry.get("corners_broken"):
        text += f" ({entry['corners_broken']} broken)"
    return text


def _table(header: list[str], rows: list[list[str]]) -> list[str]:
    return ["| " + " | ".join(header) + " |", "|" + "---|" * len(header),
            *("| " + " | ".join(row) + " |" for row in rows), ""]


def main_records(summary: dict) -> list[dict]:
    return [r for r in summary["records"] if r.get("group", "main") == "main"]


def limit_sweep_records(summary: dict) -> list[dict]:
    return [r for r in summary["records"] if r.get("group") == "limit_sweep"]


def reference_record(summary: dict, like: dict) -> dict | None:
    """The main case a sweep is measured from: same topology, objective,
    spring and exemptions as `like`, at size 1, optimized under the limits of
    the stated problem (a main case with its own "limits", such as the one
    with margins on every limit, is not a reference)."""
    kind = lambda r: (r["topology"], r["objective"], bool(r.get("spring")), tuple(r.get("exempt", ())))
    return next((r for r in main_records(summary)
                 if kind(r) == kind(like) and "seeds" in r and not r.get("limits")
                 and r.get("size_scale", 1.0) == 1.0), None)


def size_sweep_records(summary: dict) -> list[dict]:
    """Four-bar max-jump designs at every size, smallest first. The main
    four-bar case is the point at size 1."""
    sweep = [r for r in summary["records"] if r.get("group") == "size_sweep"]
    reference = reference_record(summary, sweep[0]) if sweep else None
    if reference is not None:
        sweep.append(reference)
    return sorted(sweep, key=lambda r: r.get("size_scale", 1.0))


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
        "Jump height = rise of the centre of mass after take-off (the ballistic part of the jump; "
        "how high the foot clears the ground also depends on how the leg is held in flight).", "",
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
        topology = TOPOLOGY_NAMES.get(sweep[0]["topology"], sweep[0]["topology"])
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

    limit_sweep = [r for r in limit_sweep_records(summary) if r["feasible"]]
    if limit_sweep:
        base = summary["config"]["limits"]
        reference = [r for r in [reference_record(summary, limit_sweep[0])] if r is not None]
        changed = sorted({key for r in limit_sweep for key in r.get("limits", {})})
        lines += [f"## 5. Design limits ({TOPOLOGY_NAMES.get(limit_sweep[0]['topology'], limit_sweep[0]['topology'])}, "
                  "one limit changed at a time)", "",
                  "Main case: " + ", ".join(f"{key} = {base[key]:g}" for key in changed) + ".", ""]
        lines += _table(
            ["Case", "Changed limit", "Jump height [mm]", "Rise while pushing [mm]", "Design / ideal",
             "Active limits"],
            [[r["label"],
              ", ".join(f"{k} = {v:g}" for k, v in r.get("limits", {}).items()) or "none (main case)",
              mm(m["height"]), mm(m["stance_rise"]), f"{100 * m['fraction_of_ideal']:.1f} %",
              ", ".join(LIMIT_NAMES.get(n, n) for n in m["active_limits"]) or "none"]
             for r in reference + limit_sweep for m in [r["metrics"]]])

    lines += ["## 6. Motor model: free-wheeling or braking above the no-load speed", "",
              "The model lets the motor free-wheel above its no-load speed (as with an overrunning "
              "clutch). A DC motor that stays connected brakes there instead. Every design "
              "simulated with both:", ""]
    lines += _table(
        ["Case", "Optimized with", "Highest motor speed [rad/s]", "Jump, free-wheeling motor [mm]",
         "Jump, braking motor [mm]"],
        [[r["label"], "braking motor" if r.get("parameters", {}).get("motor_brakes") else "free-wheeling motor",
          f"{m['max_motor_speed']:.1f}", mm(m["height_free_wheeling_motor"]), mm(m["height_braking_motor"])]
         for r in main for m in [r["metrics"]] if "height_braking_motor" in m])

    robust = [r for r in records if r.get("robustness") and r["feasible"]]
    if robust:
        settings = robustness_settings(summary["config"])
        lines += ["## 7. Manufacturing errors", "",
                  f"{settings['samples']} legs per design with every length off by up to "
                  f"+-{1000 * settings['length_tolerance']:g} mm and every angle by up to "
                  f"+-{settings['angle_tolerance_deg']:g} deg (uniform, independent). Limits are "
                  "those of the stated problem (a case's own stricter limits are not applied).", ""]
        lines += _table(
            ["Case", "Nominal jump [mm]", "Mean +- std [mm]", "5th percentile [mm]",
             "Meet all limits", "Cannot be built", "Limits exceeded: how often, worst case"],
            [[r["label"], mm(b["nominal"]), f"{mm(b['mean'])} +- {mm(b['std'])}", mm(b["p05"]),
              f"{100 * b['within_limits'] / b['samples']:.0f} %",
              f"{100 * b['cannot_be_built'] / b['samples']:.0f} %",
              "; ".join(f"{LIMIT_NAMES.get(n, n)} {100 * e['count'] / b['samples']:.0f} %, "
                        f"{e['worst']:.2f} {e['unit']}" for n, e in b["exceeded"].items()) or "none"]
             for r in robust for b in [r["robustness"]]])
        lines += ["Sensitivity of the jump height (central differences): mm of jump per mm of "
                  "length, or per degree of angle. Largest first.", ""]
        lines += _table(
            ["Case", "Most sensitive variables"],
            [[r["label"], ", ".join(f"{name} {value:+.3f}" for name, value in
                                     sorted(sensitivity_per_unit(r["robustness"]["sensitivities"]).items(),
                                            key=lambda item: -abs(item[1]))[:4])]
             for r in robust])
        worst = [r for r in robust if "worst_case" in r["robustness"]]
        if worst:
            lines += ["Worst case (tolerance stack-up): every error at the end of its band that hurts "
                      "the limit most. Linear prediction of that corner, checked by simulating it; for "
                      "designs with at most 10 perturbed variables all 2^n corners are checked too. "
                      "Room left before each limit (negative: exceeded). Random samples rarely hit "
                      "these corners.", ""]
            lines += _table(
                ["Case", "Corners", "Jump at its worst corner [mm]"]
                + [LIMIT_NAMES.get(n, n) for n in WORST_CASE_LIMITS],
                [[r["label"],
                  f"{w['corners']}" if w["corners"] else "linear only",
                  f"{mm(w['height_worst_corner'])} (nominal {mm(w['height_nominal'])})"]
                 + [_worst_cell(w["limits"].get(n)) for n in WORST_CASE_LIMITS]
                 for r in worst for w in [r["robustness"]["worst_case"]]])

    lines += ["## 8. Verification of the optimized designs", ""]
    lines += _table(
        ["Case", "Seeds within 1 % of the best", "Spread between seeds",
         "Change with 100x tighter tolerance", "Energy balance error / motor work",
         "Evaluations", "Time [s]"],
        [[r["label"], f"{r['n_seeds_near_best']} of {len(r['seeds'])}",
          f"{100 * r['seed_spread']:.2f} %", f"{100 * r['tolerance_check']:.1e} %",
          f"{r['metrics']['energy_error'] / r['metrics']['motor_work']:.1e}",
          f"{r['n_evaluations']}", f"{r['elapsed']:.0f}"]
         for r in main + [r for r in sweep if r not in main] + limit_sweep if "seeds" in r])
    lines += [f"Total computation time: {summary['total_elapsed']:.0f} s "
              f"on {summary['workers']} worker processes.", ""]
    return "\n".join(lines)
