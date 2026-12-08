"""Profile the cost function: where does the time of one design evaluation go?

    python scripts/profile_evaluation.py              # fast (vectorized) constraint path
    python scripts/profile_evaluation.py --reference  # object-by-object reference path

Evaluates one feasible design of each topology repeatedly and prints
  1. the wall-clock time per evaluation, split into feasibility check and jump
     simulation, and
  2. the cProfile table of the functions with the largest own time.
The designs are the best ones in results/designs/ if a study has been run,
otherwise the example designs of the test suite.
"""

from __future__ import annotations

import argparse
import cProfile
import io
import json
import pstats
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from linkjump.feasibility import check_design  # noqa: E402
from linkjump.jump import simulate_jump  # noqa: E402
from linkjump.legs import build_leg  # noqa: E402


def example_designs() -> dict:
    designs = {}
    for name in ("fourbar", "sixbar"):
        path = ROOT / "results" / "designs" / f"{name}.json"
        if path.exists():
            designs[name] = json.loads(path.read_text(encoding="utf-8"))["values"]
    if len(designs) < 2:
        from tests.designs import FOURBAR, SIXBAR

        designs = {"fourbar": FOURBAR, "sixbar": SIXBAR}
    return designs


def evaluate(topology: str, values: dict, use_compiled: bool) -> tuple[float, float, int]:
    leg = build_leg(topology, values)
    leg.model.use_compiled = use_compiled
    start = time.perf_counter()
    check_design(leg)
    middle = time.perf_counter()
    jump = simulate_jump(leg)
    return middle - start, time.perf_counter() - middle, jump.trajectory.n_rhs_evaluations


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--reference", action="store_true",
                        help="use the object-by-object constraint code instead of the vectorized one")
    parser.add_argument("--repeat", type=int, default=20)
    parser.add_argument("--top", type=int, default=12)
    args = parser.parse_args()
    use_compiled = not args.reference
    designs = example_designs()

    print(f"constraint path: {'vectorized (compiled.py)' if use_compiled else 'reference (constraints.py)'}")
    print(f"{'topology':10} {'feasibility check':>18} {'jump simulation':>16} {'total':>9} {'RHS calls':>10}")
    for topology, values in designs.items():
        evaluate(topology, values, use_compiled)  # warm-up
        timings = [evaluate(topology, values, use_compiled) for _ in range(args.repeat)]
        check = 1000 * min(t[0] for t in timings)
        jump = 1000 * min(t[1] for t in timings)
        print(f"{topology:10} {check:15.1f} ms {jump:13.1f} ms {check + jump:6.1f} ms {timings[0][2]:10d}")

    profiler = cProfile.Profile()
    profiler.enable()
    for topology, values in designs.items():
        for _ in range(5):
            evaluate(topology, values, use_compiled)
    profiler.disable()
    stream = io.StringIO()
    pstats.Stats(profiler, stream=stream).strip_dirs().sort_stats("tottime").print_stats(args.top)
    print(stream.getvalue())


if __name__ == "__main__":
    main()
