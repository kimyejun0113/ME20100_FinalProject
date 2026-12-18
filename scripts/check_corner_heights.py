"""Simulate the jump at every corner of the tolerance box.

The tolerance check of the program (linkjump/robustness.py) checks the design
rules at all corners, but simulates the jump only at the corner that a linear
estimate predicts to be the worst. This script simulates all 2^9 = 512 of them
for three saved designs, which shows how good that estimate is.

    python scripts/check_corner_heights.py        (about half a minute)
"""

from __future__ import annotations

import itertools
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from linkjump.robustness import _corner, jump_of, perturbed_variables, worst_case  # noqa: E402
from linkjump.study import make_problem  # noqa: E402

TOLERANCES = {"length": 0.5e-3, "angle": float(np.radians(1.0))}
DESIGNS = {"highest jump": "results/designs/fourbar.json",
           "margins on every rule": "results/designs/fourbar_robust.json",
           "100 mm example": "results/design_example/design.json"}


def corner_heights(path: str, signs: list[tuple]) -> list[float | None]:
    """Jump height [m] at each corner (None: the leg cannot be assembled)."""
    problem, values = load(path)
    kinds = perturbed_variables(problem)
    return [jump_of(problem, _corner(values, kinds, s, TOLERANCES))[0] for s in signs]


def load(path: str):
    """The design problem (with the original design rules) and the dimensions."""
    config = json.loads((ROOT / "configs/default.json").read_text(encoding="utf-8"))
    record = json.loads((ROOT / path).read_text(encoding="utf-8"))
    record = record.get("record", record)
    return make_problem(config, {k: v for k, v in record.items() if k != "limits"}), record["values"]


def main() -> None:
    workers = max(1, min(8, (os.cpu_count() or 2) // 2))
    with ProcessPoolExecutor(workers) as pool:
        for label, path in DESIGNS.items():
            problem, values = load(path)
            signs = list(itertools.product((-1.0, 1.0), repeat=len(perturbed_variables(problem))))
            estimate = pool.submit(worst_case, problem, values, TOLERANCES["length"], TOLERANCES["angle"])
            parts = pool.map(corner_heights, itertools.repeat(path), [signs[i::workers] for i in range(workers)])
            heights = [h for part in parts for h in part]
            built = [1000 * h for h in heights if h is not None]
            print(f"{label}: {len(heights)} corners simulated, {len(heights) - len(built)} cannot be built, "
                  f"{sum(h <= 0 for h in built)} do not jump; nominal {1000 * jump_of(problem, values)[0]:.2f} mm, "
                  f"lowest {min(built):.2f} mm, highest {max(built):.2f} mm; "
                  f"corner found by the linear estimate {1000 * estimate.result()['height_worst_corner']:.2f} mm")


if __name__ == "__main__":
    main()
