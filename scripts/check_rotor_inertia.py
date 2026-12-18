"""How much would the inertia of the motor's rotor change the jumps?

The model has no rotor inertia. A rotor of inertia J_r behind a gearbox of
ratio n acts on the crank like an inertia n^2 J_r. This script adds such a
reflected inertia to the crank of the saved designs and simulates the jump
again. The designs are not optimized again, and the values are assumptions,
not data of a real motor.

    python scripts/check_rotor_inertia.py        (a few seconds)
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

from check_corner_heights import load  # noqa: E402
from linkjump.jump import simulate_jump  # noqa: E402
from linkjump.legs import build_leg  # noqa: E402

REFLECTED_INERTIA = (0.0, 0.001, 0.003, 0.01)     # kg m^2 at the crank
DESIGNS = {"single link": "results/designs/single_link.json",
           "four-bar": "results/designs/fourbar.json",
           "six-bar": "results/designs/sixbar.json",
           "four-bar, margins on every rule": "results/designs/fourbar_robust.json",
           "100 mm example": "results/design_example/design.json",
           "four-bar + spring, braking motor": "results/designs/fourbar_spring_brake.json",
           "four-bar + spring, free-wheeling motor": "results/designs/fourbar_spring.json"}


def jump_with_rotor(path: str, inertia: float) -> float:
    """Jump height [m] of a saved design with `inertia` added to its crank."""
    problem, values = load(path)
    leg = build_leg(problem.topology, values, problem.params)
    leg.crank.inertia += inertia
    return simulate_jump(leg, rtol=problem.rtol).height


def main() -> None:
    print("jump height [mm] with a reflected rotor inertia at the crank [kg m^2]")
    print(f"{'design':40s}" + "".join(f"{inertia:>9g}" for inertia in REFLECTED_INERTIA))
    for label, path in DESIGNS.items():
        print(f"{label:40s}" + "".join(f"{1000 * jump_with_rotor(path, inertia):9.1f}"
                                       for inertia in REFLECTED_INERTIA))


if __name__ == "__main__":
    main()
