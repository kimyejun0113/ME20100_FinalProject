"""Two measurements behind the computational choices of the study.

    python scripts/benchmark.py              # both parts (about 5 minutes)
    python scripts/benchmark.py --part integrators
    python scripts/benchmark.py --part parallel

1. Integrators: the optimized four-bar jump simulated with four
   scipy.integrate.solve_ivp methods at several tolerances. The error of the
   jump height is measured against DOP853 at rtol 1e-13; for each run the
   right-hand-side evaluations and the wall-clock time are recorded
   (work-precision diagram).
2. Parallel scaling, measured twice with 1, 2, 4, 8, 12 and 16 worker
   processes:
   a. a fixed batch of 640 feasible four-bar designs near the optimum (each
      one fully simulated), evaluated with a process pool: how well the
      evaluations themselves run in parallel on this machine;
   b. a short differential-evolution run of the four-bar, as in the study:
      the design must be identical for every worker count.
   Speed-up and parallel efficiency are reported. For the batch the speed-up
   is split into its two factors: speed-up = workers x (time of one
   evaluation on 1 worker / on p workers) x (share of the time the workers
   are busy).

Writes results/benchmark.json, results/benchmark.md and
results/figures/benchmark.png.
"""

from __future__ import annotations

import argparse
import json
import os
import platform
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from linkjump.jump import simulate_jump  # noqa: E402
from linkjump.legs import build_leg  # noqa: E402
from linkjump.optimize import optimize  # noqa: E402
from linkjump.study import load_config, make_problem  # noqa: E402

METHODS = ("DOP853", "RK45", "LSODA", "Radau")
TOLERANCES = (1e-4, 1e-5, 1e-6, 1e-7, 1e-8, 1e-9, 1e-10)
WORKERS = (1, 2, 4, 8, 12, 16)
REFERENCE_RTOL = 1e-13


def fourbar_design() -> dict:
    path = ROOT / "results" / "designs" / "fourbar.json"
    if path.exists():
        return json.loads(path.read_text(encoding="utf-8"))["values"]
    from tests.designs import FOURBAR
    return FOURBAR


def _timed_jump(values: dict, method: str, rtol: float, repeats: int):
    """Best-of-`repeats` wall-clock time (the leg is rebuilt every time, as
    in the optimization); also returns the result of the last run."""
    best = np.inf
    for _ in range(repeats):
        leg = build_leg("fourbar", values)
        start = time.perf_counter()
        result = simulate_jump(leg, rtol=rtol, atol=rtol * 1e-2, method=method)
        best = min(best, time.perf_counter() - start)
    return result, best


def integrators(repeats: int = 3) -> list[dict]:
    values = fourbar_design()
    reference, _ = _timed_jump(values, "DOP853", REFERENCE_RTOL, 1)
    rows = []
    for method in METHODS:
        for rtol in TOLERANCES:
            try:
                result, elapsed = _timed_jump(values, method, rtol, repeats)
            except RuntimeError as error:          # an integrator that gives up
                rows.append({"method": method, "rtol": rtol, "failed": str(error)})
                continue
            rows.append({
                "method": method, "rtol": rtol,
                "height_error": abs(result.height - reference.height) / reference.height,
                "takeoff_time_error": abs(result.stance_time - reference.stance_time),
                "energy_error": result.energy_error,
                "n_rhs": result.trajectory.n_rhs_evaluations,
                "time": elapsed,
                "end_reason": result.end_reason,
            })
            print(f"  {method:6s} rtol {rtol:.0e}: error {rows[-1]['height_error']:.1e}  "
                  f"{rows[-1]['n_rhs']:6d} rhs  {1000 * elapsed:7.1f} ms")
    return rows


def _fourbar_problem():
    config = load_config(ROOT / "configs" / "default.json")
    case = next(c for c in config["cases"] if c["name"] == "fourbar")
    return make_problem(config, case), config["optimizer"]["population"]


def batch_designs(problem, n: int = 640, spread: float = 0.01, seed: int = 0) -> np.ndarray:
    """`n` feasible designs around the optimum: every continuous variable
    moved by up to `spread` of its range (the population late in a run)."""
    rng = np.random.default_rng(seed)
    x0 = problem.encode(fourbar_design())
    low, high = np.array(problem.bounds, dtype=float).T
    free = ~np.asarray(problem.integrality, dtype=bool)
    designs = []
    while len(designs) < n:
        x = x0.copy()
        x[free] += spread * (high - low)[free] * rng.uniform(-1, 1, free.sum())
        x = np.clip(x, low, high)
        if problem(x) < 0.0:            # feasible: cost is minus the jump height
            designs.append(x)
    return np.array(designs)


_PROBLEM = None


def _init_worker() -> None:
    global _PROBLEM
    _PROBLEM, _ = _fourbar_problem()


def _timed_cost(x) -> tuple[float, float]:
    start = time.perf_counter()
    cost = _PROBLEM(x)
    return cost, time.perf_counter() - start


def parallel_batch(n: int = 640) -> list[dict]:
    """Evaluate the same batch with a pool of 1 to 16 processes. Each
    evaluation is timed inside its worker, which separates the two possible
    losses: workers waiting (busy share < 1) and every evaluation getting
    slower when more cores run (per-evaluation time)."""
    from multiprocessing import Pool

    problem, _ = _fourbar_problem()
    designs = batch_designs(problem, n)
    rows = []
    for workers in WORKERS:
        with Pool(workers, initializer=_init_worker) as pool:
            pool.map(_timed_cost, designs[:workers])        # start-up not timed
            start = time.perf_counter()
            results = pool.map(_timed_cost, designs)
            elapsed = time.perf_counter() - start
        times = np.array([r[1] for r in results])
        rows.append({"workers": workers, "time": elapsed, "n_evaluations": len(designs),
                     "x": [float(r[0]) for r in results],
                     "evaluation_time": float(times.mean()),
                     "evaluation_time_max": float(times.max()),
                     "busy_share": float(times.sum() / (workers * elapsed))})
        print(f"  batch, {workers:2d} workers: {elapsed:6.1f} s, "
              f"{1000 * times.mean():.1f} ms per evaluation, busy {rows[-1]['busy_share']:.2f}")
    _speedup(rows)
    return rows


def _speedup(rows: list[dict]) -> None:
    t1 = rows[0]["time"]
    for row in rows:
        row["speedup"] = t1 / row["time"]
        row["efficiency"] = row["speedup"] / row["workers"]
        row["same_design"] = row["x"] == rows[0]["x"]


def parallel(generations: int = 15) -> list[dict]:
    problem, population = _fourbar_problem()
    rows = []
    for workers in WORKERS:
        run = optimize(problem, seed=0, workers=workers, population=population,
                       max_generations=generations, tolerance=0.0)
        rows.append({"workers": workers, "time": run.elapsed, "n_evaluations": run.n_evaluations,
                     "cost": run.cost, "x": [float(v) for v in run.x]})
        print(f"  optimization, {workers:2d} workers: {run.elapsed:6.1f} s  "
              f"{run.n_evaluations} evaluations  cost {run.cost:+.6f}")
    _speedup(rows)
    return rows


def _scaling_table(rows: list[dict], same_label: str) -> list[str]:
    lines = [f"| Workers | Time [s] | Speed-up | Efficiency | {same_label} |", "|---|---|---|---|---|"]
    lines += [f"| {r['workers']} | {r['time']:.1f} | {r['speedup']:.2f} | "
              f"{100 * r['efficiency']:.0f} % | {'yes' if r['same_design'] else 'NO'} |" for r in rows]
    return lines


def markdown(data: dict) -> str:
    lines = ["# Benchmarks (scripts/benchmark.py)", "",
             f"Machine: {data['machine']}.", ""]
    if "integrators" in data:
        lines += ["## Integrators: optimized four-bar jump", "",
                  "Error of the jump height against DOP853 at rtol 1e-13 (atol = rtol / 100). "
                  "Time: best of three runs. The study uses DOP853 at rtol 1e-8.", "",
                  "| Method | rtol | Height error | Right-hand sides | Time [ms] |",
                  "|---|---|---|---|---|"]
        for r in data["integrators"]:
            if "failed" in r:
                lines.append(f"| {r['method']} | {r['rtol']:.0e} | failed | | |")
            else:
                lines.append(f"| {r['method']} | {r['rtol']:.0e} | {r['height_error']:.1e} | "
                             f"{r['n_rhs']} | {1000 * r['time']:.1f} |")
        lines.append("")
    if "parallel_batch" in data:
        rows = data["parallel_batch"]
        lines += ["## Parallel scaling (a): a fixed batch of feasible four-bar designs", "",
                  f"{rows[0]['n_evaluations']} designs near the optimum, each checked and simulated. "
                  "Process start-up not timed. Each evaluation is also timed inside its worker.", "",
                  "| Workers | Time [s] | Speed-up | Efficiency | Time per evaluation [ms] | "
                  "Workers busy | Same costs as 1 worker |", "|---|---|---|---|---|---|---|"]
        lines += [f"| {r['workers']} | {r['time']:.1f} | {r['speedup']:.2f} | {100 * r['efficiency']:.0f} % | "
                  f"{1000 * r['evaluation_time']:.1f} | {100 * r['busy_share']:.0f} % | "
                  f"{'yes' if r['same_design'] else 'NO'} |" for r in rows]
        last = rows[-1]
        lines += ["", f"Speed-up with {last['workers']} workers = {last['workers']} x "
                  f"{rows[0]['evaluation_time'] / last['evaluation_time']:.2f} (each evaluation slower) x "
                  f"{last['busy_share']:.2f} (busy) = {last['speedup']:.2f}.", ""]
    if "parallel" in data:
        rows = data["parallel"]
        lines += ["## Parallel scaling (b): differential evolution of the four-bar", "",
                  f"{rows[0]['n_evaluations']} evaluations ({data['generations']} generations of "
                  "150 designs from a random start), seed 0.", ""]
        lines += _scaling_table(rows, "Same design as 1 worker")
        lines.append("")
    return "\n".join(lines)


def figure(data: dict, path: Path) -> None:
    import matplotlib.pyplot as plt

    from linkjump.plots import PALETTE as COLORS   # also sets the common figure style

    parts = [k for k in ("integrators", "parallel") if k in data]
    fig, axes = plt.subplots(1, len(parts), figsize=(5.2 * len(parts), 3.8), squeeze=False)
    for ax, part in zip(axes[0], parts):
        if part == "integrators":
            for color, method in zip(COLORS, METHODS):
                rows = [r for r in data["integrators"] if r["method"] == method and "failed" not in r]
                err = [max(r["height_error"], 1e-14) for r in rows]
                ax.loglog([1000 * r["time"] for r in rows], err, "o-", color=color, ms=5,
                          lw=1.5, label=method)
            study = next(r for r in data["integrators"] if r["method"] == "DOP853" and r["rtol"] == 1e-8)
            ax.plot(1000 * study["time"], study["height_error"], "o", ms=13, mfc="none",
                    mec=COLORS[0], mew=1.5)
            ax.annotate("DOP853, rtol 1e-8\n(used in the study)",
                        (1000 * study["time"], study["height_error"]), xytext=(-20, -34),
                        textcoords="offset points", fontsize=8, ha="right")
            ticks = [20, 50, 100, 200, 500]
            ax.set_xticks(ticks, [str(v) for v in ticks])
            ax.minorticks_off()
            ax.set_xlabel("time per jump simulation [ms]")
            ax.set_ylabel("relative error of the jump height")
            ax.set_title("Integrators (rtol 1e-4 ... 1e-10)")
            ax.legend()
        else:
            p = np.array([r["workers"] for r in data["parallel"]])
            ax.plot(p, p, ":", color="0.5", label="ideal")
            if "parallel_batch" in data:
                rows = data["parallel_batch"]
                ax.plot(p, [r["workers"] * rows[0]["evaluation_time"] / r["evaluation_time"] for r in rows],
                        "--", color=COLORS[0], lw=1.5, label="batch, if no worker ever waited")
                ax.plot(p, [r["speedup"] for r in rows], "o-", color=COLORS[0], ms=6, lw=2,
                        label="batch of feasible designs")
            ax.plot(p, [r["speedup"] for r in data["parallel"]], "o-", color=COLORS[1], ms=6, lw=2,
                    label="differential evolution (as in the study)")
            ax.set_xlabel("worker processes")
            ax.set_ylabel("speed-up")
            ax.set_title("Parallel evaluation")
            ax.set_ylim(0, None)
            ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--part", choices=("all", "integrators", "parallel"), default="all")
    parser.add_argument("--generations", type=int, default=30)
    parser.add_argument("--output", default=str(ROOT / "results"))
    args = parser.parse_args(argv)
    output = Path(args.output)
    path = output / "benchmark.json"
    data = json.loads(path.read_text(encoding="utf-8")) if path.exists() else {}
    data["machine"] = (f"{platform.processor() or platform.machine()}, {os.cpu_count()} logical CPUs, "
                       f"Python {platform.python_version()}")
    if args.part in ("all", "integrators"):
        print("integrators")
        data["integrators"] = integrators()
    if args.part in ("all", "parallel"):
        print("parallel scaling")
        data["parallel_batch"] = parallel_batch()
        data.pop("evaluation_time", None)
        data["parallel"] = parallel(args.generations)
        data["generations"] = args.generations
        for key in ("serial_fraction", "serial_fraction_batch"):
            data.pop(key, None)
    path.write_text(json.dumps(data, indent=2), encoding="utf-8")
    (output / "benchmark.md").write_text(markdown(data), encoding="utf-8")
    (output / "figures").mkdir(parents=True, exist_ok=True)
    figure(data, output / "figures" / "benchmark.png")
    print(markdown(data))


if __name__ == "__main__":
    main()
