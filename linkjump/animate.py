"""Animation of the jumps, all designs side by side on a common clock.

The stance phase is the simulated motion. For the flight phase the leg is
frozen in its last pose and moved along the ballistic path of the centre of
mass; this is exact for the centre of mass, and only a drawing convention for
the shape of the leg in the air.
"""

from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation, PillowWriter

from .plots import INK, DesignView, _leg_axes, draw_leg, leg_extent, load_views


def pose_at(view: DesignView, time: float) -> np.ndarray:
    """Coordinates of every body of a design at `time` after the start."""
    trajectory = view.jump.trajectory
    stance_time = trajectory.t[-1]
    if time <= stance_time:
        return np.array([np.interp(time, trajectory.t, trajectory.q[:, k])
                         for k in range(trajectory.q.shape[1])])
    gravity = view.leg.params.gravity
    velocity = max(view.jump.takeoff_velocity, 0.0)
    flight_time = min(time - stance_time, 2.0 * velocity / gravity)   # until it lands again
    q = trajectory.q[-1].copy()
    q[1::3] += velocity * flight_time - 0.5 * gravity * flight_time**2
    return q


def save_animation(summary: dict, path: str | Path, fps: int = 30, slow_motion: float = 4.0) -> Path | None:
    views = load_views(summary)
    if not views:
        return None
    gravity = views[0].leg.params.gravity
    duration = max(view.jump.stance_time + 2.0 * max(view.jump.takeoff_velocity, 0.0) / gravity
                   for view in views)
    times = np.arange(0.0, duration + 0.05, 1.0 / (fps * slow_motion))
    half_width, stance_top = leg_extent(views)
    top = stance_top + max(view.jump.height for view in views)

    fig, axes = plt.subplots(1, len(views), figsize=(2.4 * len(views), 4.2), sharey=True)
    axes = np.atleast_1d(axes)

    def draw(frame: int):
        for ax, view in zip(axes, views):
            ax.clear()
            _leg_axes(ax, half_width, top)
            draw_leg(ax, view.leg, pose_at(view, times[frame]), view.color)
            ax.set_title(f"{view.label}\n{1000 * view.jump.height:.0f} mm", fontsize=8)
        axes[0].set_ylabel("height above ground [m]")
        fig.suptitle(f"t = {1000 * times[frame]:.0f} ms   ({slow_motion:g}x slow motion)",
                     fontsize=9, color=INK)

    animation = FuncAnimation(fig, draw, frames=len(times))
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    animation.save(path, writer=PillowWriter(fps=fps), dpi=90)
    plt.close(fig)
    return path
