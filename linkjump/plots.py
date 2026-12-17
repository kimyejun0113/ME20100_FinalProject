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
from .theory import PointMassRobot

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
    """One view per feasible design of the main cases (not the size sweep).
    The colour is tied to the position of the design in the summary, so it
    does not change if another one is dropped."""
    from .summary import main_records

    views = []
    for i, record in enumerate(main_records(summary)):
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
        ax.text(height, y, f"  {height:.0f} mm", va="center", zorder=3,
                bbox=dict(facecolor="white", edgecolor="none", pad=0.5))
    ax.set_yticks(positions, [view.label for view in views])
    ax.tick_params(axis="y", colors=INK, length=0)
    ax.set_xlabel("jump height: rise of the centre of mass after take-off [mm]")
    ax.grid(axis="y", visible=False)
    ax.set_xlim(0, 1.18 * max(1000 * view.jump.height for view in views))
    limit = 1000 * _robot(_reference_view(views)).power_limited_height
    ax.axvline(limit, color=MUTED, linewidth=1.0, linestyle="--")
    ax.annotate(f"power limit without a spring ({limit:.0f} mm)", (limit, 1.0),
                xycoords=("data", "axes fraction"), xytext=(4, -2), textcoords="offset points",
                va="top", color=MUTED, fontsize=8)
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
    for ax, level, text, below in ((ax_speed, best_speed, "speed of peak power", True),
                                   (ax_speed, motor.no_load_speed, "no-load speed (torque = 0)", False),
                                   (ax_power, peak_power, "peak motor power", False)):
        ax.axhline(level, color=MUTED, linewidth=1.0, linestyle="--")
        ax.annotate(text, (1.0, level), xycoords=("axes fraction", "data"),
                    xytext=(-2, -10 if below else 3), textcoords="offset points", ha="right",
                    color=MUTED, fontsize=8)
    # A spring drives the crank far beyond the no-load speed; keep the motor range readable.
    top = 1.6 * motor.no_load_speed
    fastest = max(float(np.max(view.motor_speed)) for view in views)
    if fastest > top:
        ax_speed.annotate(f"off the scale: up to {fastest:.0f} rad/s\n(spring drives the crank)",
                          (0.03, 0.97), xycoords="axes fraction", va="top", color=MUTED, fontsize=8)
    ax_speed.set(xlabel="time [ms]", ylabel="motor speed [rad/s]", title="Motor speed during the push",
                 ylim=(min(0.0, min(float(np.min(view.motor_speed)) for view in views)) - 0.03 * top, top))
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
    # Spring heights are ten times larger: give them their own panel so the others stay readable.
    groups = [[v for v in optimized if v.leg.spring is None], [v for v in optimized if v.leg.spring is not None]]
    groups = [group for group in groups if group]
    fig, axes = plt.subplots(1, len(groups), figsize=(4.6 * len(groups), 3.4), squeeze=False)
    for ax, group in zip(axes[0], groups):
        for view in group:
            for k, seed in enumerate(view.record["seeds"]):
                history = np.array(seed["history"])
                height = np.where(history <= 0.0, -1000 * history, np.nan)  # infeasible: no height yet
                ax.plot(np.arange(1, history.size + 1), height, color=view.color, linewidth=1.2,
                        label=view.label if k == 0 else None)
        ax.set(xlabel="generation", ylabel="best jump height so far [mm]",
               title="with a spring" if group[0].leg.spring is not None else "without a spring")
    fig.suptitle("Optimizer convergence (one line per random seed)", fontsize=10)
    handles = [h for ax in axes[0] for h in ax.get_legend_handles_labels()[0]]
    labels = [l for ax in axes[0] for l in ax.get_legend_handles_labels()[1]]
    fig.legend(handles, labels, loc="upper center", bbox_to_anchor=(0.5, -0.02),
               ncol=min(len(labels), 3), fontsize=8)
    fig.tight_layout()
    return fig


def _robot(view: DesignView) -> PointMassRobot:
    return PointMassRobot.from_parameters(view.leg.params, view.leg.model.total_mass())


def _fourbar_view(views: list[DesignView]) -> DesignView | None:
    for view in views:
        r = view.record
        if r["topology"] == "fourbar" and r["objective"] == "jump" and not r.get("spring"):
            return view
    return None


def _reference_view(views: list[DesignView]) -> DesignView:
    """The four-bar max-jump design if there is one, else the first design."""
    return _fourbar_view(views) or views[0]


def figure_variables(view: DesignView, box: tuple[float, float, float, float]):
    """What the design variables of a four-bar leg mean, drawn on the optimized
    design at full extension (crouched pose faint)."""
    leg, values = view.leg, view.record["values"]
    q0, q1 = view.jump.trajectory.q[0], view.jump.trajectory.q[-1]
    trunk, crank, coupler, rocker = leg.links[:4]
    at = lambda link, name: link.points[name].position(q1)
    hip, pivot = at(trunk, "hip"), at(trunk, "rocker_pivot")
    a_joint, b_joint, foot = at(crank, "A"), at(coupler, "B"), at(coupler, "F")
    mm = lambda value: f"{1000 * value:.0f}"

    fig, ax = plt.subplots(figsize=(7.6, 5.4))
    ax.set_aspect("equal")
    ax.grid(False)
    x_min, x_max, y_min, y_max = box
    ax.add_patch(plt.Rectangle((hip[0] + x_min, hip[1] + y_min), x_max - x_min, y_max - y_min,
                               fill=False, edgecolor=MUTED, linestyle="--", linewidth=1.0))
    ax.annotate("size box, fixed to the trunk", (hip[0] + x_min, hip[1] + y_max),
                xytext=(2, 4), textcoords="offset points", color=MUTED, fontsize=8)
    ax.axhline(0.0, color=MUTED, linewidth=1.0)
    ax.annotate("frictionless ground", (hip[0] + x_min, 0.0), xytext=(2, -11),
                textcoords="offset points", color=MUTED, fontsize=8)
    ax.axvline(0.0, color=GRID, linewidth=1.0, zorder=0)
    draw_leg(ax, leg, q0, view.color, alpha=0.2)
    draw_leg(ax, leg, q1, view.color)
    for point, name in ((hip, "O"), (a_joint, "A"), (b_joint, "B"), (pivot, "O4"), (foot, "F")):
        ax.annotate(name, point, xytext=(-12, 3), textcoords="offset points", fontsize=8.5,
                    weight="bold")

    notes = [
        (hip, "O: hip = motor axis, on the vertical rail\n"
              f"crank_start = {np.degrees(values['crank_start']):.0f} deg (crank angle when crouched)\n"
              f"crank_travel = {np.degrees(values['crank_travel']):.0f} deg (rotation during the push)"),
        ((hip + a_joint) / 2, f"crank_length  O-A = {mm(values['crank_length'])} mm"),
        (pivot, f"O4: rocker pivot on the trunk\n(rocker_pivot_x, rocker_pivot_y) = "
                f"({mm(values['rocker_pivot_x'])}, {mm(values['rocker_pivot_y'])}) mm from O"),
        ((a_joint + b_joint) / 2, f"coupler_length  A-B = {mm(values['coupler_length'])} mm"),
        ((pivot + b_joint) / 2, f"rocker_length  O4-B = {mm(values['rocker_length'])} mm"),
        (foot, f"F: foot, a point fixed on the coupler\n(foot_x, foot_y) = "
               f"({mm(values['foot_x'])}, {mm(values['foot_y'])}) mm\nin the coupler frame "
               "(origin A, x axis along A-B)"),
    ]
    notes.sort(key=lambda note: -note[0][1])
    for k, (target, text) in enumerate(notes):
        ax.annotate(text, target, xytext=(1.04, 1.0 - k / (len(notes) - 0.4)),
                    textcoords="axes fraction", fontsize=8, va="top",
                    arrowprops=dict(arrowstyle="-", color=MUTED, linewidth=0.7,
                                    shrinkA=0, shrinkB=3, relpos=(0, 0.85)))
    ax.set_title("Design variables of the four-bar leg, shown on the optimized design\n"
                 "(fully extended; faint: crouched). branch: which of the two ways the loop "
                 "A-B-O4 closes.", fontsize=9, loc="left")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("height above ground [m]")
    ax.set_xlim(hip[0] + x_min - 0.02, hip[0] + x_max + 0.02)
    ax.set_ylim(-0.03, hip[1] + y_max + 0.03)
    return fig


def figure_theory(summary: dict, views: list[DesignView]):
    """Every design against the point-mass yardsticks (linkjump/theory.py).
    Left: jump height against the rise while pushing (the stroke). Right: the
    share of the ideal transmission each design reaches at its own stroke."""
    from .summary import size_sweep_records

    reference = _robot(_reference_view(views))
    strokes = np.linspace(0.002, 0.30, 80)
    ideal = [1000 * reference.ideal_height(s) for s in strokes]
    constant = [1000 * reference.constant_ratio_height(s) for s in strokes]

    fig, (ax, ax_share) = plt.subplots(1, 2, figsize=(10.0, 4.0), gridspec_kw={"width_ratios": [1.5, 1]})
    ax.plot(1000 * strokes, ideal, color=INK, linewidth=1.6, label="ideal transmission (theory)")
    ax.plot(1000 * strokes, constant, color=INK, linewidth=1.2, linestyle=":",
            label="best constant ratio (theory)")
    limit = 1000 * reference.power_limited_height
    ax.axhline(limit, color=MUTED, linewidth=1.0, linestyle="--")
    ax.annotate(f"power limit {limit:.0f} mm", (1.0, limit), xycoords=("axes fraction", "data"),
                xytext=(-2, 3), textcoords="offset points", ha="right", color=MUTED, fontsize=8)

    sweep = [r for r in size_sweep_records(summary) if r["feasible"]]
    if sweep:
        xs = [1000 * r["metrics"]["stance_rise"] for r in sweep]
        ys = [1000 * r["metrics"]["height"] for r in sweep]
        ax.plot(xs, ys, color=MUTED, linewidth=1.0, marker="s", markersize=5,
                markerfacecolor="white", label="optimized, box scaled")
        # One label per cluster of points; scale 1 is the coloured four-bar dot itself.
        labels: list[tuple[list[str], float, float]] = []
        for r, x, y in zip(sweep, xs, ys):
            if r["size_scale"] == 1.0:
                continue
            if labels and abs(x - labels[-1][1]) < 5.0 and abs(y - labels[-1][2]) < 1.0:
                labels[-1][0].append(f"x{r['size_scale']:g}")
            else:
                labels.append(([f"x{r['size_scale']:g}"], x, y))
        for names, x, y in labels:
            ax.annotate(", ".join(names), (x, y), xytext=(4, 6), textcoords="offset points",
                        fontsize=7.5, color=MUTED)
    shown = [v for v in views if v.leg.spring is None]
    for view in shown:
        ax.plot(1000 * view.jump.stance_rise, 1000 * view.jump.height, "o", color=view.color,
                markersize=8, markeredgecolor="white", markeredgewidth=1.0, label=view.label)
    ax.set(xlabel="rise of the centre of mass while pushing (stroke) [mm]",
           ylabel="jump height [mm]", xlim=(0, 300), ylim=(0, 1.15 * limit),
           title="Designs against the theory (no spring)")
    ax.legend(fontsize=7.5, loc="lower right")

    rows = [(v.label, v.record["metrics"]["fraction_of_ideal"], v.color) for v in shown]
    rows += [(r.get("label") or f"{r['topology']}, size x{r['size_scale']:g}",
              r["metrics"]["fraction_of_ideal"], MUTED)
             for r in sweep if r.get("group") == "size_sweep"]
    positions = np.arange(len(rows))[::-1]
    for y, (name, share, color) in zip(positions, rows):
        ax_share.barh(y, 100 * share, height=0.6, color=color)
        ax_share.text(100 * share, y, f" {100 * share:.1f} %", va="center", fontsize=8)
    ax_share.set_yticks(positions, [name for name, _, _ in rows], fontsize=8)
    ax_share.tick_params(axis="y", colors=INK, length=0)
    ax_share.grid(axis="y", visible=False)
    ax_share.set(xlim=(0, 125), xlabel="jump height / ideal at the same stroke [%]",
                 title="How close to the ideal transmission")
    fig.text(0.01, -0.03, f"Theory curves for a point mass of {reference.mass:.3f} kg (four-bar robot); "
             "the percentages use each design's own mass.", fontsize=7.5, color=MUTED)
    fig.tight_layout()
    return fig


def figure_leverage(views: list[DesignView]):
    """Leverage (body rise per radian of crank) along the stroke, against the
    leverage of the ideal transmission. Small leverage = large force, slow body."""
    reference = _robot(_reference_view(views))
    fig, ax = plt.subplots(figsize=(6.6, 3.8))
    top = 0.0
    for view in views:
        rise = view.sweep.trunk_height - view.sweep.trunk_height[0]
        ax.plot(1000 * rise, 1000 * view.sweep.leverage, color=view.color, label=view.label)
        top = max(top, rise[-1])
    heights = np.linspace(0.0, top, 60)
    ax.plot(1000 * heights, 1000 * reference.ideal_leverage(heights), color=INK, linewidth=1.4,
            linestyle="--", label="ideal transmission (theory)")
    ax.set(xlabel="rise of the hip from the crouch [mm]", ylabel="leverage d(height)/d(crank angle) [mm/rad]",
           title="Leverage along the stroke")
    _legend_below(fig, ax, len(views) + 1)
    return fig


def _record_color(summary: dict, record: dict) -> str:
    """Colour of a main design (same as in every other figure); grey otherwise."""
    from .summary import main_records

    names = [r["name"] for r in main_records(summary)]
    return PALETTE[names.index(record["name"]) % len(PALETTE)] if record["name"] in names else MUTED


def figure_limits(summary: dict):
    """Jump height of the four-bar when one design limit is changed."""
    from .summary import limit_sweep_records, reference_record

    sweep = [r for r in limit_sweep_records(summary) if r["feasible"]]
    keys = sorted({key for r in sweep for key in r.get("limits", {})})
    if not keys:
        return None
    base = summary["config"]["limits"]
    reference = reference_record(summary, sweep[0])
    if reference is not None and not reference["feasible"]:
        reference = None
    titles = {"transmission_min_deg": ("smallest transmission angle allowed [deg]", 1.0),
              "slide_ratio": ("foot slide allowed [% of the rise]", 100.0)}
    fig, axes = plt.subplots(1, len(keys), figsize=(4.2 * len(keys), 3.2), squeeze=False, sharey=True)
    for ax, key in zip(axes[0], keys):
        label, factor = titles.get(key, (key, 1.0))
        points = [(r["limits"][key], r) for r in sweep if key in r.get("limits", {})]
        if reference is not None:
            points.append((base[key], reference))
        points.sort(key=lambda item: item[0])
        xs = [factor * value for value, _ in points]
        ys = [1000 * r["metrics"]["height"] for _, r in points]
        ax.plot(xs, ys, color=MUTED, linewidth=1.0, zorder=1)
        for x, y, (_, r) in zip(xs, ys, points):
            main = r is reference
            ax.plot(x, y, "o", color=_record_color(summary, r) if main else "white",
                    markeredgecolor=_record_color(summary, r) if main else INK, markersize=7, zorder=2)
            ax.annotate(f"{y:.1f}", (x, y), xytext=(0, 7), textcoords="offset points", ha="center",
                        fontsize=8)
        ax.set(xlabel=label, title="stricter to the right" if key == "transmission_min_deg"
               else "stricter to the left")
        ax.title.set_fontsize(8)
        ax.title.set_color(MUTED)
    axes[0][0].set_ylabel("jump height [mm]")
    low, high = axes[0][0].get_ylim()
    axes[0][0].set_ylim(low - 0.5, high + 0.8)
    fig.suptitle("Four-bar optimized again with one design limit changed "
                 "(filled: the main design)", fontsize=10)
    fig.tight_layout()
    return fig


def figure_robustness(summary: dict):
    """Built legs with random manufacturing errors: spread of the jump height,
    and how many still meet the design limits."""
    records = [r for r in summary["records"] if r.get("robustness") and r["feasible"]]
    if not records:
        return None
    fig, (ax_h, ax_ok) = plt.subplots(1, 2, figsize=(10.0, 0.45 * len(records) + 1.6),
                                      gridspec_kw={"width_ratios": [1.4, 1]}, sharey=True)
    positions = np.arange(len(records))[::-1]
    rng = np.random.default_rng(0)
    for y, r in zip(positions, records):
        b, color = r["robustness"], _record_color(summary, r)
        change = 100 * (np.array(b["heights"]) / b["nominal"] - 1.0)
        ax_h.plot(change, y + rng.uniform(-0.18, 0.18, change.size), "o", color=color,
                  markersize=2.5, alpha=0.6, markeredgewidth=0)
        ax_h.plot([np.percentile(change, 5)] * 2, [y - 0.3, y + 0.3], color=INK, linewidth=1.2)
        worst = b.get("worst_case", {})
        if worst.get("height_worst_corner"):
            ax_h.plot(100 * (worst["height_worst_corner"] / b["nominal"] - 1.0), y, "x", color=INK,
                      markersize=7, markeredgewidth=1.6)
        share = 100 * b["within_limits"] / b["samples"]
        ax_ok.barh(y, share, height=0.55, color=color)
        label = f" {share:.0f} %"
        if worst.get("corners"):
            broken = worst.get("corners_breaking_a_limit")
            if broken is not None:
                label += f"   corners: {worst['corners'] - broken} of {worst['corners']} OK"
        ax_ok.text(share, y, label, va="center", fontsize=8)
    ax_h.axvline(0.0, color=MUTED, linewidth=1.0, linestyle="--")
    ax_h.set_yticks(positions, [r["label"] for r in records], fontsize=8)
    ax_h.tick_params(axis="y", colors=INK, length=0)
    ax_h.grid(axis="y", visible=False)
    settings = summary["config"].get("robustness", {})
    ax_h.set(xlabel="change of the jump height [%]  (bar: 5th percentile, x: worst corner)",
             title=f"Jump of {records[0]['robustness']['samples']} built legs each")
    ax_ok.set(xlim=(0, 170), xlabel="built legs that meet every design limit [%]",
              title="Design limits after manufacturing")
    ax_ok.set_xticks([0, 25, 50, 75, 100])
    ax_ok.grid(axis="y", visible=False)
    fig.text(0.01, -0.02, f"Every length off by up to +-{1000 * settings.get('length_tolerance', 0.5e-3):g} mm, "
             f"every angle by up to +-{settings.get('angle_tolerance_deg', 1.0):g} deg (uniform). "
             "Limits as stated in the problem.", fontsize=7.5, color=MUTED)
    fig.tight_layout()
    return fig


def save_all_figures(summary: dict, output_dir: str | Path) -> list[Path]:
    views = load_views(summary)
    if not views:
        return []
    folder = Path(output_dir) / "figures"
    folder.mkdir(parents=True, exist_ok=True)
    box = tuple(summary["config"]["limits"]["box"])
    figures = {}
    if _fourbar_view(views) is not None:
        figures["variables"] = figure_variables(_fourbar_view(views), box)
    figures |= {
        "theory": figure_theory(summary, views),
        "leverage": figure_leverage(views),
        "designs": figure_designs(views),
        "comparison": figure_comparison(views),
        "motor": figure_motor(views),
        "forces": figure_forces(views),
        "convergence": figure_convergence(summary, views),
        "limits": figure_limits(summary),
        "robustness": figure_robustness(summary),
    }
    figures = {name: fig for name, fig in figures.items() if fig is not None}
    paths = []
    for name, fig in figures.items():
        paths.append(folder / f"{name}.png")
        fig.savefig(paths[-1])
        plt.close(fig)
    return paths
