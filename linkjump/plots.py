"""Figures of the design study.

All figures are drawn from the saved designs: each design is rebuilt and
re-simulated here, so the figures can be regenerated at any time with

    python -m linkjump.study --figures-only

Colour identifies the design and is the same in every figure. Values are also
printed as text (and are in summary.md), so no figure depends on colour alone.
"""

from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from .feasibility import static_foot_force
from .legs import Leg

# Fixed categorical order (colour-blind checked); a design keeps its colour.
PALETTE = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]
INK, MUTED, GRID = "#1f1f1f", "#6b6b6b", "#e3e3e3"

plt.rcParams.update({
    "font.size": 9, "axes.edgecolor": MUTED, "axes.labelcolor": INK, "text.color": INK,
    "xtick.color": MUTED, "ytick.color": MUTED, "axes.spines.top": False,
    "axes.spines.right": False, "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6,
    "lines.linewidth": 2.0, "legend.frameon": False, "figure.dpi": 150, "savefig.bbox": "tight",
})


class DesignView:
    """A saved design, rebuilt and simulated, with the series used in the plots."""

    def __init__(self, summary: dict, record: dict, color: str) -> None:
        from .study import evaluate_record  # here to avoid a circular import

        self.record = record
        self.label = record["label"]
        self.color = color
        evaluation = evaluate_record(summary["config"], record)
        if not evaluation.feasible:
            raise ValueError(f"saved design '{record['name']}' is not feasible under this "
                             f"configuration: {', '.join(evaluation.reasons)}")
        self.leg: Leg = evaluation.leg
        self.sweep = evaluation.feasibility.sweep
        self.jump = evaluation.jump
        self.static_force = static_foot_force(self.leg, self.sweep)

        trajectory, leg = self.jump.trajectory, self.leg
        i_crank, i_trunk = 3 * leg.crank.index + 2, 3 * leg.trunk.index + 1
        self.t = trajectory.t
        self.travel = leg.drive_direction * (trajectory.q[:, i_crank] - leg.crank_start)
        self.motor_speed = leg.drive_direction * trajectory.v[:, i_crank]
        self.motor_torque = np.array([leg.motor.torque(w) for w in self.motor_speed])
        self.trunk_height = trajectory.q[:, i_trunk]


def load_views(summary: dict) -> list[DesignView]:
    """One view per feasible design. The colour is tied to the position of
    the design in the summary, so it does not change if another one is dropped."""
    views = []
    for i, record in enumerate(summary["records"]):
        if not record["feasible"]:
            continue
        try:
            views.append(DesignView(summary, record, PALETTE[i % len(PALETTE)]))
        except ValueError as error:
            print(f"skipped in figures: {error}")
    return views


# ---- drawing a leg ----------------------------------------------------------
def draw_leg(ax, leg: Leg, q: np.ndarray, color: str, alpha: float = 1.0, linewidth: float = 2.2) -> None:
    for link in leg.links:
        for start, end in link.segments:
            p1, p2 = link.points[start].position(q), link.points[end].position(q)
            ax.plot([p1[0], p2[0]], [p1[1], p2[1]], color=color, alpha=alpha,
                    linewidth=linewidth, solid_capstyle="round")
    trunk = leg.links[0]
    pivots = np.array([point.position(q) for point in trunk.points.values()])
    ax.plot(pivots[:, 0], pivots[:, 1], color=INK, alpha=alpha, linewidth=linewidth + 1.5,
            solid_capstyle="round")
    joints = np.array([point.position(q) for point in leg.joints[:-1]])
    ax.plot(joints[:, 0], joints[:, 1], "o", color="white", markeredgecolor=color,
            alpha=alpha, markersize=4, markeredgewidth=1.2)
    foot = leg.foot.position(q)
    ax.plot(foot[0], foot[1], "o", color=color, alpha=alpha, markersize=6)


def _leg_axes(ax, half_width: float = 0.2, y_top: float = 0.36) -> None:
    ax.set_aspect("equal")
    ax.set_xlim(-half_width, half_width)
    ax.set_ylim(-0.02, y_top)
    ax.axhline(0.0, color=MUTED, linewidth=1.0)
    ax.axvline(0.0, color=GRID, linewidth=1.0, zorder=0)   # the rail
    ax.grid(False)
    ax.set_xticks([])


def leg_extent(views: list["DesignView"]) -> tuple[float, float]:
    """(half width, height) that contain every design during its whole stance."""
    points = np.concatenate([
        np.array([point.position(q) for point in view.leg.joints])
        for view in views for q in (view.jump.trajectory.q[0], view.jump.trajectory.q[-1])])
    return float(np.max(np.abs(points[:, 0]))) + 0.03, float(np.max(points[:, 1])) + 0.05


# ---- figures ----------------------------------------------------------------
def figure_designs(views: list[DesignView]):
    """Every design at its start pose (faint) and at the end of stance."""
    half_width, top = leg_extent(views)
    fig, axes = plt.subplots(1, len(views), figsize=(2.6 * len(views), 3.6), sharey=True)
    for ax, view in zip(np.atleast_1d(axes), views):
        _leg_axes(ax, half_width, top)
        draw_leg(ax, view.leg, view.jump.trajectory.q[0], view.color, alpha=0.3)
        draw_leg(ax, view.leg, view.jump.trajectory.q[-1], view.color)
        ax.set_title(f"{view.label}\n{1000 * view.jump.height:.0f} mm", fontsize=9)
    np.atleast_1d(axes)[0].set_ylabel("height above ground [m]")
    fig.suptitle("Leg designs: crouched (faint) and at the end of the push", y=1.02, fontsize=10)
    return fig


def figure_comparison(views: list[DesignView]):
    """Jump height of every design."""
    fig, ax = plt.subplots(figsize=(6.4, 0.5 * len(views) + 1.2))
    positions = np.arange(len(views))[::-1]
    for y, view in zip(positions, views):
        height = 1000 * view.jump.height
        ax.barh(y, height, height=0.55, color=view.color)
        ax.text(height, y, f"  {height:.0f} mm", va="center")
    ax.set_yticks(positions, [view.label for view in views])
    ax.tick_params(axis="y", colors=INK, length=0)
    ax.set_xlabel("jump height: rise of the centre of mass after take-off [mm]")
    ax.grid(axis="y", visible=False)
    ax.set_xlim(0, 1.18 * max(1000 * view.jump.height for view in views))
    ax.set_title("Jump height by design", loc="left", fontsize=10)
    return fig


def figure_motor(views: list[DesignView]):
    """How each design uses the motor: its speed and the power it delivers.
    The motor gives its peak power at half the no-load speed."""
    motor = views[0].leg.motor
    fig, (ax_speed, ax_power) = plt.subplots(1, 2, figsize=(9.0, 3.6))
    for view in views:
        ax_speed.plot(1000 * view.t, view.motor_speed, color=view.color, label=view.label)
        ax_power.plot(1000 * view.t, view.motor_torque * view.motor_speed, color=view.color)
    best_speed = motor.no_load_speed / 2.0
    peak_power = motor.stall_torque * motor.no_load_speed / 4.0
    for ax, level, text in ((ax_speed, best_speed, "speed of peak power"),
                            (ax_speed, motor.no_load_speed, "no-load speed (torque = 0)"),
                            (ax_power, peak_power, "peak motor power")):
        ax.axhline(level, color=MUTED, linewidth=1.0, linestyle="--")
        ax.annotate(text, (1.0, level), xycoords=("axes fraction", "data"), xytext=(-2, 3),
                    textcoords="offset points", ha="right", color=MUTED, fontsize=8)
    ax_speed.set(xlabel="time [ms]", ylabel="motor speed [rad/s]", title="Motor speed during the push")
    ax_power.set(xlabel="time [ms]", ylabel="motor power [W]", title="Power delivered by the motor")
    _legend_below(fig, ax_speed, len(views))
    return fig


def figure_forces(views: list[DesignView]):
    """Static foot force along the stroke, and the actual ground force in time."""
    fig, (ax_static, ax_dynamic) = plt.subplots(1, 2, figsize=(9.0, 3.6))
    for view in views:
        fraction = np.linspace(0.0, 100.0, view.static_force.size)
        ax_static.plot(fraction, view.static_force, color=view.color, label=view.label)
        ax_dynamic.plot(1000 * view.t, view.jump.normal_force, color=view.color)
    weight = views[0].leg.model.total_mass() * views[0].leg.params.gravity
    for ax in (ax_static, ax_dynamic):
        ax.axhline(weight, color=MUTED, linewidth=1.0, linestyle="--")
        ax.annotate("robot weight", (1.0, weight), xycoords=("axes fraction", "data"),
                    xytext=(-2, 3), textcoords="offset points", ha="right", color=MUTED, fontsize=8)
    ax_static.set(xlabel="crank travel [% of stroke]", ylabel="foot force [N]",
                  title="Force the stalled motor alone can produce", yscale="log")
    ax_dynamic.set(xlabel="time [ms]", ylabel="ground force [N]",
                   title="Ground force during the jump")
    _legend_below(fig, ax_static, len(views))
    return fig


def _legend_below(fig, ax, n_series: int) -> None:
    fig.legend(*ax.get_legend_handles_labels(), loc="upper center", bbox_to_anchor=(0.5, -0.02),
               ncol=min(n_series, 3), fontsize=8)


def figure_convergence(summary: dict, views: list[DesignView]):
    """Best jump height found so far, per generation and per seed."""
    optimized = [view for view in views
                 if "seeds" in view.record and view.record["objective"] == "jump"]
    fig, ax = plt.subplots(figsize=(6.4, 3.4))
    for view in optimized:
        for k, seed in enumerate(view.record["seeds"]):
            history = np.array(seed["history"])
            height = np.where(history <= 0.0, -1000 * history, np.nan)  # infeasible: no height yet
            ax.plot(np.arange(1, history.size + 1), height, color=view.color, linewidth=1.4,
                    label=view.label if k == 0 else None)
    ax.set(xlabel="generation", ylabel="best jump height so far [mm]",
           title="Optimizer convergence (one line per random seed)")
    _legend_below(fig, ax, 2)  # two columns: the four cases fit in two rows
    return fig


def save_all_figures(summary: dict, output_dir: str | Path) -> list[Path]:
    views = load_views(summary)
    if not views:
        return []
    folder = Path(output_dir) / "figures"
    folder.mkdir(parents=True, exist_ok=True)
    figures = {
        "designs": figure_designs(views),
        "comparison": figure_comparison(views),
        "motor": figure_motor(views),
        "forces": figure_forces(views),
        "convergence": figure_convergence(summary, views),
    }
    paths = []
    for name, fig in figures.items():
        paths.append(folder / f"{name}.png")
        fig.savefig(paths[-1])
        plt.close(fig)
    return paths
