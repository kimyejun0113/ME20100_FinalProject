"""Draw the figures of REPORT.md (Korean labels, only what the text talks about)
from the saved designs, as SVG files in docs/. The full figures with every
design are in results/figures.

    python scripts/make_report_figures.py
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from linkjump.plots import draw_leg  # noqa: E402
from linkjump.study import evaluate_record  # noqa: E402
from linkjump.theory import PointMassRobot  # noqa: E402

plt.rcParams["font.family"] = ["Malgun Gothic", "DejaVu Sans"]  # Korean labels
plt.rcParams["axes.unicode_minus"] = False
plt.rcParams["font.size"] = 9
RED = "#c0392b"


def joints(leg, q) -> dict:
    """Positions of the joints in pose q."""
    trunk, crank, coupler = leg.links[:3]
    named = {"O": (trunk, "hip"), "O4": (trunk, "rocker_pivot"), "A": (crank, "A"),
             "B": (coupler, "B"), "F": (coupler, "F")}
    return {key: tuple(link.points[name].position(q)) for key, (link, name) in named.items()}


def draw(ax, p: dict, x: float, lift: float) -> dict:
    """One pose, moved sideways by x and up by `lift`; returns the moved joints."""
    p = {key: (px + x, py + lift) for key, (px, py) in p.items()}
    line = lambda a, b, **style: ax.plot(*zip(p[a], p[b]), color="black", solid_capstyle="round", **style)
    ax.plot([x, x], [-0.0, 0.285], color="black", linewidth=0.6, linestyle=(0, (8, 3, 2, 3)), zorder=0)
    ax.add_patch(plt.Polygon([p["A"], p["B"], p["F"]], facecolor="0.85", edgecolor="black", linewidth=1.3))
    line("O", "O4", linewidth=5.5)
    line("O", "A", linewidth=2.4)
    line("O4", "B", linewidth=1.3)
    for key in ("A", "B", "O4"):
        ax.plot(*p[key], "o", markersize=5, markerfacecolor="white", markeredgecolor="black", zorder=5)
    ax.plot(*p["O"], "o", markersize=11, markerfacecolor="white", markeredgecolor="black",
            markeredgewidth=1.5, zorder=5)
    ax.plot(*p["F"], "o", markersize=6, color="black", zorder=5)
    return p


def load(config: dict, name: str):
    """A saved design, rebuilt and simulated."""
    record = json.loads((ROOT / f"results/designs/{name}.json").read_text(encoding="utf-8"))
    return evaluate_record(config, record)


def save(fig, name: str) -> None:
    fig.savefig(ROOT / f"docs/{name}.svg", bbox_inches="tight", pad_inches=0.03, metadata={"Date": None})
    plt.close(fig)


def motor_series(evaluation) -> tuple:
    """Time [ms], motor speed [rad/s] and motor power [W] during the push."""
    leg, trajectory = evaluation.leg, evaluation.jump.trajectory
    speed = leg.drive_direction * trajectory.v[:, 3 * leg.crank.index + 2]
    power = speed * np.array([leg.motor.torque(w) for w in speed])
    return 1000 * trajectory.t, speed, power


def figure_leg_jump(evaluation) -> None:
    """The parts of the four-bar leg and one jump: crouch, take-off, top."""
    q, height = evaluation.jump.trajectory.q, evaluation.jump.height
    fig, ax = plt.subplots(figsize=(8.4, 4.1))
    ax.set_aspect("equal")
    ax.axis("off")
    ax.plot([-0.1, 0.72], [0, 0], color="black", linewidth=1.2)
    crouch = draw(ax, joints(evaluation.leg, q[0]), 0.0, 0.0)
    takeoff = draw(ax, joints(evaluation.leg, q[-1]), 0.27, 0.0)
    top = draw(ax, joints(evaluation.leg, q[-1]), 0.60, height)

    middle = lambda a, b: ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
    center = tuple(sum(takeoff[k][i] for k in "ABF") / 3 for i in (0, 1))
    for text, target, place in (
            ("모터", takeoff["O"], (0.345, 0.245)),
            ("몸통", middle(takeoff["O"], takeoff["O4"]), (0.345, 0.185)),
            ("로커", middle(takeoff["O4"], takeoff["B"]), (0.345, 0.135)),
            ("커플러 (발이 달린 링크)", center, (0.345, 0.080)),
            ("크랭크", middle(takeoff["O"], takeoff["A"]), (0.185, 0.185)),
            ("발", takeoff["F"], (0.345, 0.022))):
        ax.annotate(text, target, xytext=place, va="center",
                    arrowprops=dict(arrowstyle="-", linewidth=0.6, shrinkA=1, shrinkB=2))

    def span(x: float, low: float, high: float, text: str) -> None:
        ax.annotate("", (x, high), xytext=(x, low),
                    arrowprops=dict(arrowstyle="<->", linewidth=0.9, shrinkA=0, shrinkB=0))
        ax.text(x - 0.006, (low + high) / 2, text, ha="right", va="center")

    for (x0, x1), y in (((0.0, 0.27), crouch["O"][1]), ((0.125, 0.60), takeoff["O"][1]),
                        ((0.515, 0.60), top["O"][1])):
        ax.plot([x0, x1], [y, y], color="black", linewidth=0.5, linestyle=":")
    span(0.14, crouch["O"][1], takeoff["O"][1], "행정\n(지면을\n미는 구간)")
    span(0.53, takeoff["O"][1], top["O"][1], "점프 높이")
    for x, text in ((0.0, "(1) 웅크린 자세"), (0.27, "(2) 이륙"), (0.60, "(3) 최고점")):
        ax.text(x, -0.022, text, fontsize=9.5, ha="center", va="top")
    ax.set_xlim(-0.11, 0.73)
    ax.set_ylim(-0.05, 0.30)
    save(fig, "leg_jump")


def figure_legs(designs: list[tuple]) -> None:
    """Every kind of leg, crouched (grey) and at take-off (black)."""
    fig, axes = plt.subplots(1, len(designs), figsize=(9.6, 2.7), sharey=True)
    for ax, (label, evaluation) in zip(axes, designs):
        q = evaluation.jump.trajectory.q
        draw_leg(ax, evaluation.leg, q[0], "0.72", alpha=0.6, linewidth=1.4)
        draw_leg(ax, evaluation.leg, q[-1], "black", linewidth=1.5)
        ax.axhline(0.0, color="black", linewidth=0.9)
        ax.set(xlim=(-0.115, 0.115), ylim=(-0.015, 0.27), aspect="equal")
        ax.axis("off")
        ax.text(0.5, -0.02, f"{label}\n{1000 * evaluation.jump.height:.1f} mm",
                transform=ax.transAxes, ha="center", va="top")
    fig.subplots_adjust(wspace=0.05)
    save(fig, "legs")


def figure_motor_use(best, strongest) -> None:
    """Speed and power of the motor: the best jumper against the strongest leg."""
    fig, axes = plt.subplots(1, 2, figsize=(8.4, 2.9))
    for evaluation, color, style in ((best, "black", "-"), (strongest, RED, "--")):
        t, speed, power = motor_series(evaluation)
        axes[0].plot(t, speed, color=color, linestyle=style)
        axes[1].plot(t, power, color=color, linestyle=style)
    for ax, level, text in ((axes[0], 20, "한계 속도 (토크 0)"), (axes[1], 10, "모터의 최대 출력")):
        ax.axhline(level, color="0.5", linewidth=0.8, linestyle=":")
        ax.text(232, level, text, color="0.3", ha="right", va="bottom", fontsize=8.5)
    axes[0].text(124, 18.2, "힘이 가장 센 다리", color=RED, va="center")
    axes[0].text(100, 7.9, "가장 높이 뛰는 다리", va="center")
    axes[1].text(124, 2.6, "힘이 가장 센 다리", color=RED, va="center")
    axes[1].text(100, 9.0, "가장 높이 뛰는 다리", va="center")
    axes[0].set(xlabel="시간 [ms]", ylabel="모터 속도 [rad/s]", ylim=(0, 23), xlim=(0, 235))
    axes[1].set(xlabel="시간 [ms]", ylabel="모터 출력 [W]", ylim=(0, 11.5), xlim=(0, 235))
    for ax in axes:
        ax.spines[["top", "right"]].set_visible(False)
    fig.subplots_adjust(wspace=0.25)
    save(fig, "motor_use")


def figure_benchmark(designs: list[tuple]) -> None:
    """Jump height against stroke: the theory curve and the designs found."""
    reference = designs[0][1].leg
    robot = PointMassRobot.from_parameters(reference.params, reference.model.total_mass())
    strokes = np.linspace(0.002, 0.25, 100)
    fig, ax = plt.subplots(figsize=(5.6, 3.1))
    ax.plot(1000 * strokes, [1000 * robot.ideal_height(s) for s in strokes], color="black", linewidth=1.3)
    ax.text(62, 37.5, "이론 기준", ha="right")
    limit = 1000 * robot.power_limited_height
    ax.axhline(limit, color="0.5", linewidth=0.8, linestyle=":")
    ax.text(2, limit + 0.6, f"행정이 무한히 길 때: {limit:.0f} mm", color="0.3", fontsize=8.5)
    for label, evaluation, offset, align in designs:
        x, y = 1000 * evaluation.jump.stance_rise, 1000 * evaluation.jump.height
        ax.plot(x, y, "o", color=RED, markersize=5.5)
        ax.annotate(f"{label} {y:.1f} mm", (x, y), xytext=offset, textcoords="offset points", ha=align,
                    arrowprops=dict(arrowstyle="-", linewidth=0.6, shrinkB=3) if offset[1] < -30 else None)
    ax.set(xlabel="행정 [mm]", ylabel="점프 높이 [mm]", xlim=(0, 250), ylim=(0, 54))
    ax.spines[["top", "right"]].set_visible(False)
    save(fig, "benchmark")


def main() -> None:
    config = json.loads((ROOT / "results/summary.json").read_text(encoding="utf-8"))["config"]
    single, fourbar, sixbar, force, spring = (
        load(config, name) for name in
        ("single_link", "fourbar", "sixbar", "fourbar_force", "fourbar_spring_brake"))
    figure_leg_jump(fourbar)
    figure_legs([("단일 링크", single), ("4절 링크", fourbar), ("6절 링크", sixbar),
                 ("4절, 힘이 가장 세도록", force), ("4절 + 스프링", spring)])
    figure_motor_use(fourbar, force)
    figure_benchmark([("4절 링크", fourbar, (14, -50), "center"), ("6절 링크", sixbar, (8, -12), "left"),
                              ("단일 링크", single, (0, -17), "center"),
                              ("힘이 가장 센 4절 링크", force, (8, -3), "left")])


if __name__ == "__main__":
    main()
