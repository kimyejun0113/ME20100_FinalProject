"""Window for the design tool (tkinter, part of the Python standard library).

    python -m linkjump.app

Left: the inputs, in two modes, with the instant estimate of the surrogate.

* "Target jump": the jump height to reach, the body mass without motor, the
  leg size and the manufacturing tolerances. The motor catalog
  (configs/motors.json) is screened while a value changes.
  "Design the leg" optimizes the four-bar for the lightest motor that passes
  and checks it against manufacturing errors (2 to 3 minutes).
* "Given motor": the motor, the body mass and the leg size; "Design the leg"
  optimizes the four-bar for this motor and checks it.

Below them, "Open a design" shows a saved design at once, without
optimizing: the example of docs/TECHNICAL_REPORT.md 6.9, the designs of the study, or a
design.json saved earlier.

Right, three pages:

* "Leg & jump": the key numbers of the design and its jump, played in slow
  motion (play, pause, drag the time slider).
* "Motor screening": the predicted jump of every catalog motor.
* "Report": the full text report.

"Save design..." writes design.json, leg.png and jump.gif into a folder. All
computations are in linkjump/design.py (tested there); this file is only the
window.
"""

from __future__ import annotations

import json
import queue
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

import numpy as np

from .dataset import INPUT_RANGES, ROOT
from .design import (CONFIG_FILE, Robot, design_for_target, format_value, load_catalog, optimize_leg, predict,
                     report, report_inverse, save, screen_motors, tolerance_check, tolerance_lines)

# (name, label, unit, slider range, step, start value)
TARGET_FIELDS = (
    ("target_mm", "Jump height to reach", "mm", (10.0, 250.0), 1.0, 100.0),
    ("body_mass", "Body mass without motor", "kg", (0.3, 2.5), 0.05, 0.85),
    ("size_scale", "Leg size (1 = 150 x 300 mm box)", "x", (0.5, 1.6), 0.05, 1.0),
    ("length_tolerance_mm", "Length tolerance", "+- mm", (0.0, 1.0), 0.1, 0.5),
    ("angle_tolerance_deg", "Angle tolerance", "+- deg", (0.0, 2.0), 0.1, 1.0),
)
# The slider ranges are a bit wider than the data of the surrogate model, so
# extrapolation can be tried (the estimate then says so).
MOTOR_FIELDS = (
    ("stall_torque", "Motor stall torque", "N m", (0.5, 6.0), 0.05, 2.0),
    ("no_load_speed", "Motor no-load speed", "rad/s", (5.0, 60.0), 0.5, 20.0),
    ("trunk_mass", "Body mass with motor", "kg", (0.3, 3.0), 0.05, 1.0),
    ("size_scale", "Leg size (1 = 150 x 300 mm box)", "x", (0.4, 1.8), 0.05, 1.0),
)
# Saved designs that open at once (label, file); missing files are left out.
GALLERY = (
    ("Example: 100 mm target, 0.85 kg body", "results/design_example/design.json"),
    ("Study: four-bar, max jump", "results/designs/fourbar.json"),
    ("Study: four-bar with margins", "results/designs/fourbar_robust.json"),
    ("Study: six-bar", "results/designs/sixbar.json"),
    ("Study: single link", "results/designs/single_link.json"),
    ("Study: four-bar + spring", "results/designs/fourbar_spring.json"),
    ("Study: strongest leg (max force)", "results/designs/fourbar_force.json"),
)

BG, PANEL, INK, MUTED, LINE = "#ffffff", "#f3f5f8", "#1f1f1f", "#6b6b6b", "#dfe3e8"
BLUE, BLUE_DARK, ORANGE, GREEN, RED = "#257de0", "#1b62b5", "#f47230", "#0f8a4a", "#d93025"
FONT = ("Segoe UI", 9)


def sharp_text_on_windows() -> None:
    """Without this, Windows with display scaling draws the window blurred."""
    try:
        import ctypes
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except (AttributeError, OSError):
        pass    # not Windows, or an old version


def fixed_canvas(root: tk.Misc, parent: tk.Misc, figure, width: str, height: str, on_resize):
    """A matplotlib canvas of fixed size in screen units ("10c"), so the window
    looks the same at any display scaling. Matplotlib resizes the canvas for
    the display when it is shown (<Map>); this sets the size back after it."""
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

    size = {"width": root.winfo_fpixels(width), "height": root.winfo_fpixels(height)}
    figure.set_size_inches(size["width"] / figure.dpi, size["height"] / figure.dpi)
    canvas = FigureCanvasTkAgg(figure, master=parent)
    widget = canvas.get_tk_widget()
    widget.configure(highlightthickness=0, **size)

    def keep_size() -> None:
        widget.configure(**size)
        figure.set_size_inches(size["width"] / figure.dpi, size["height"] / figure.dpi, forward=False)
        on_resize()
    widget.bind("<Map>", lambda _event: root.after(100, keep_size), add="+")
    return canvas


def load_design(path: Path) -> dict:
    """A saved design (design.json of this tool, or a design of the study in
    results/designs/), rebuilt and simulated again (a fraction of a second)."""
    from .study import evaluate_record, load_config

    data = json.loads(Path(path).read_text(encoding="utf-8"))
    record = data.get("record", data)
    if "robot" in record:       # made by the design tool
        config = load_config(CONFIG_FILE)
    else:                       # a design of the study: its own configuration
        config = json.loads((ROOT / "results" / "summary.json").read_text(encoding="utf-8"))["config"]
    evaluation = evaluate_record(config, record)
    if not evaluation.feasible:
        raise ValueError(f"the design does not meet its rules any more: {', '.join(evaluation.reasons)}")
    result = {"config": config, "record": record, "evaluation": evaluation}
    result.update({key: data[key] for key in ("motor", "tolerance") if key in data})
    return {"result": result, "prediction": data.get("prediction"), "label": record.get("label", Path(path).stem)}


def design_text(label: str, result: dict) -> str:
    """Report of a design that was opened from a file."""
    record, m = result["record"], result["record"]["metrics"]
    lines = [label, "",
             f"  jump height             {1000 * m['height']:6.1f} mm",
             f"  stroke                  {1000 * m['stance_rise']:6.1f} mm",
             f"  share of the ideal      {100 * m.get('fraction_of_ideal', float('nan')):6.1f} %",
             f"  limits it rests on      {', '.join(m.get('active_limits', [])) or 'none'}",
             "  design:"]
    lines += [f"    {k:16s} {format_value(k, v)}" for k, v in record["values"].items()]
    if "tolerance" in result:
        lines += [""] + tolerance_lines(result["tolerance"])
    return "\n".join(lines)


# ---- the jump, played in the window -------------------------------------------------
class JumpPlayer:
    """The leg of a design and its jump, drawn frame by frame: the simulated
    push, then the flight along the ballistic path (as linkjump/animate.py)."""

    SPEEDS = {"slow motion x10": 10.0, "slow motion x4": 4.0, "real time": 1.0}
    FPS = 30

    def __init__(self, root: tk.Misc, parent: ttk.Frame) -> None:
        from matplotlib.figure import Figure

        self.root = root
        self.figure = Figure(facecolor=BG)
        self.canvas = fixed_canvas(root, parent, self.figure, "14c", "10.5c", self.redraw)
        self.canvas.get_tk_widget().grid(row=1, column=0, sticky="n", pady=(6, 0))

        controls = ttk.Frame(parent)
        controls.grid(row=2, column=0, sticky="ew", pady=(4, 0))
        self.play_button = ttk.Button(controls, text="Play jump", width=12, command=self.toggle, state="disabled")
        self.play_button.pack(side="left")
        self.speed = tk.StringVar(value="slow motion x4")
        speed = ttk.Combobox(controls, textvariable=self.speed, values=list(self.SPEEDS), state="readonly", width=15)
        speed.pack(side="left", padx=6)
        speed.bind("<<ComboboxSelected>>", lambda _event: self.change_speed())
        self.position = tk.DoubleVar(value=0.0)
        self.scrub = ttk.Scale(controls, from_=0, to=1, variable=self.position, command=self.scrubbed)
        self.scrub.pack(side="left", fill="x", expand=True, padx=6)
        self.clock = ttk.Label(controls, text="", style="Muted.TLabel", width=16)
        self.clock.pack(side="left")

        self.evaluation = None
        self.playing = False
        self.frame = 0
        self.setting = False
        self.blank("Press 'Design the leg', or open a saved design,\nto see it jump")

    # ---- set-up ----
    def blank(self, text: str) -> None:
        self.evaluation = None
        self.playing = False
        self.figure.clear()
        ax = self.figure.add_subplot(111)
        ax.axis("off")
        ax.text(0.5, 0.5, text, ha="center", va="center", color=MUTED, fontsize=9)
        self.play_button.configure(state="disabled")
        self.clock.configure(text="")
        self.canvas.draw()

    def load(self, evaluation, push_label: str = "push\n(motor)", autoplay: bool = True) -> None:
        self.playing = False
        self.push_label = push_label
        self.evaluation = evaluation
        leg, jump = evaluation.leg, evaluation.jump
        gravity = leg.params.gravity
        self.stance_time = float(jump.trajectory.t[-1])
        velocity = max(jump.takeoff_velocity, 0.0)
        self.duration = self.stance_time + 2.0 * velocity / gravity
        q_end = jump.trajectory.q[-1]
        self.top_point = max(leg.links[0].points.values(), key=lambda point: point.position(q_end)[1])
        self.rise = velocity**2 / (2.0 * gravity)       # rise of every point in flight = the jump height
        self.make_times(0.0)
        self.redraw()
        self.play_button.configure(state="normal", text="Play jump")
        if autoplay:
            self.root.after(400, self.toggle)

    def make_times(self, fraction: float) -> None:
        from .animate import pose_at

        step = 1.0 / (self.FPS * self.SPEEDS[self.speed.get()])
        self.times = np.append(np.arange(0.0, self.duration, step), self.duration)
        self.poses = [pose_at(self.evaluation, t) for t in self.times]
        self.trail = np.array([self.top_point.position(q) for q in self.poses])
        self.frame = int(round(fraction * (len(self.times) - 1)))
        self.scrub.configure(to=len(self.times) - 1)
        self.set_scrub(self.frame)

    def redraw(self) -> None:
        """Axes, the still parts (crouch, heights) and the moving artists."""
        if self.evaluation is None:
            self.canvas.draw()
            return
        from .plots import _leg_axes

        leg, jump = self.evaluation.leg, self.evaluation.jump
        q0, q_end = jump.trajectory.q[0], jump.trajectory.q[-1]
        points = np.array([[point.position(q) for link in leg.links for point in link.points.values()]
                           for q in jump.trajectory.q[::4]]).reshape(-1, 2)
        half_width = float(np.max(np.abs(points[:, 0]))) + 0.04
        crouch_top = self.top_point.position(q0)[1]
        takeoff_top = self.top_point.position(q_end)[1]
        apex = takeoff_top + self.rise
        top = max(float(np.max(points[:, 1])), apex) + 0.035

        self.figure.clear()
        ax = self.figure.add_subplot(111)
        _leg_axes(ax, half_width, top)
        right = half_width + 0.45 * top          # room for the heights, right of the leg
        ax.set_xlim(-half_width, right)
        ax.set_ylabel("height above ground [m]")
        self.figure.subplots_adjust(left=0.12, right=0.98, top=0.98, bottom=0.03)

        self.leg_artists(ax, q0, ORANGE, alpha=0.2)     # the leg at the start of the push, faint
        x = half_width + 0.04 * top
        for y, text in ((crouch_top, "start of push"), (takeoff_top, "take-off"), (apex, "top of jump")):
            ax.plot([-half_width, x], [y, y], color=LINE, lw=0.8, ls="--", zorder=0)
            ax.text(-half_width, y, " " + text, color=MUTED, fontsize=7, va="bottom")
        ax.annotate("", xy=(x, apex), xytext=(x, takeoff_top),
                    arrowprops={"arrowstyle": "<->", "color": BLUE, "lw": 1.3, "shrinkA": 0, "shrinkB": 0})
        ax.text(x, 0.5 * (takeoff_top + apex), f"  jump\n  {1000 * jump.height:.1f} mm", color=BLUE, fontsize=9,
                ha="left", va="center", fontweight="bold")
        ax.annotate("", xy=(x, takeoff_top), xytext=(x, crouch_top),
                    arrowprops={"arrowstyle": "<->", "color": ORANGE, "lw": 1.0, "shrinkA": 0, "shrinkB": 0})
        ax.text(x, 0.5 * (crouch_top + takeoff_top), "  " + self.push_label.replace("\n", "\n  "), color=ORANGE,
                fontsize=8, ha="left", va="center")

        self.path, = ax.plot([], [], color=BLUE, lw=1.0, alpha=0.5)
        self.update_leg = self.leg_artists(ax, q0, ORANGE)
        self.phase = ax.text(0.99, 0.995, "", transform=ax.transAxes, ha="right", va="top", fontsize=8,
                             color=INK)
        self.show_frame(self.frame)

    def leg_artists(self, ax, q, color: str, alpha: float = 1.0):
        """Draw the leg (as linkjump.plots.draw_leg) and return a function
        that moves it to another pose."""
        leg = self.evaluation.leg
        segments = [(link.points[a], link.points[b]) for link in leg.links for a, b in link.segments]
        trunk_points = list(leg.links[0].points.values())
        joints = leg.joints[:-1]
        lines = [ax.plot([], [], color=color, alpha=alpha, lw=2.6, solid_capstyle="round")[0] for _ in segments]
        trunk, = ax.plot([], [], color=INK, alpha=alpha, lw=4.2, solid_capstyle="round")
        dots, = ax.plot([], [], "o", color="white", markeredgecolor=color, alpha=alpha, ms=5, mew=1.4)

        def update(q) -> None:
            for line, (a, b) in zip(lines, segments):
                pa, pb = a.position(q), b.position(q)
                line.set_data([pa[0], pb[0]], [pa[1], pb[1]])
            p = np.array([point.position(q) for point in trunk_points])
            trunk.set_data(p[:, 0], p[:, 1])
            p = np.array([point.position(q) for point in joints])
            dots.set_data(p[:, 0], p[:, 1])
        update(q)
        return update

    # ---- playing ----
    def show_frame(self, frame: int) -> None:
        t = self.times[frame]
        self.update_leg(self.poses[frame])
        self.path.set_data(self.trail[:frame + 1, 0], self.trail[:frame + 1, 1])
        phase = "push (motor drives the leg)" if t < self.stance_time else "flight"
        self.phase.set_text(f"t = {1000 * t:.0f} ms, {phase}")
        self.clock.configure(text=f"{1000 * t:.0f} / {1000 * self.duration:.0f} ms")
        self.canvas.draw()

    def tick(self) -> None:
        if not self.playing or self.evaluation is None:
            return
        start = time.perf_counter()
        self.show_frame(self.frame)
        self.set_scrub(self.frame)
        if self.frame >= len(self.times) - 1:
            self.playing = False
            self.play_button.configure(text="Replay")
            return
        self.frame += 1
        spent = time.perf_counter() - start
        self.root.after(max(1, int(1000 * (1.0 / self.FPS - spent))), self.tick)

    def toggle(self) -> None:
        if self.evaluation is None:
            return
        if self.playing:
            self.playing = False
            self.play_button.configure(text="Play jump")
            return
        if self.frame >= len(self.times) - 1:
            self.frame = 0
        self.playing = True
        self.play_button.configure(text="Pause")
        self.tick()

    def set_scrub(self, frame: int) -> None:
        self.setting = True
        self.position.set(frame)
        self.setting = False

    def scrubbed(self, value) -> None:
        if self.setting or self.evaluation is None:
            return
        self.playing = False
        self.play_button.configure(text="Play jump")
        self.frame = int(round(float(value)))
        self.show_frame(self.frame)

    def change_speed(self) -> None:
        if self.evaluation is None:
            return
        fraction = self.frame / max(len(self.times) - 1, 1)
        self.make_times(fraction)
        self.show_frame(self.frame)


# ---- the window -----------------------------------------------------------------
class DesignApp:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        root.title("Jumping leg designer")
        root.configure(background=BG)
        self.style()
        self.messages: queue.Queue = queue.Queue()
        self.catalog = load_catalog()
        self.current: dict | None = None      # the design shown: result, prediction, label
        self.prediction = None
        self.screen: list[dict] = []
        self.busy = False

        left = ttk.Frame(root, padding=(16, 12, 12, 12))
        left.grid(row=0, column=0, sticky="ns")
        ttk.Separator(root, orient="vertical").grid(row=0, column=1, sticky="ns")
        right = ttk.Frame(root, padding=(12, 12, 16, 12))
        right.grid(row=0, column=2, sticky="nsew")
        root.columnconfigure(2, weight=1)
        root.rowconfigure(0, weight=1)
        self.build_inputs(left)
        self.build_pages(right)
        self.update_prediction()
        self.update_screen()

    def style(self) -> None:
        root = self.root
        style = ttk.Style(root)
        style.theme_use("clam")
        bold = (FONT[0], FONT[1], "bold")
        style.configure(".", background=BG, foreground=INK, font=FONT, bordercolor=LINE, lightcolor=BG,
                        darkcolor=BG, troughcolor=PANEL)
        style.configure("Title.TLabel", font=("Segoe UI Semibold", 15))
        style.configure("Section.TLabel", font=bold)
        style.configure("Muted.TLabel", foreground=MUTED)
        style.configure("Panel.TFrame", background=PANEL)
        style.configure("Panel.TLabel", background=PANEL)
        style.configure("PanelMuted.TLabel", background=PANEL, foreground=MUTED, font=(FONT[0], 8))
        style.configure("Value.TLabel", background=PANEL, font=("Segoe UI Semibold", 14))
        style.configure("Panel.TButton", padding=(6, 1))
        style.configure("TNotebook", background=BG, borderwidth=0, tabmargins=(0, 0, 0, 0))
        style.configure("TNotebook.Tab", padding=(12, 4), background=PANEL, bordercolor=LINE)
        style.map("TNotebook.Tab", background=[("selected", BG)], foreground=[("!selected", MUTED)])
        style.configure("TButton", padding=(10, 4), background=PANEL)
        style.map("TButton", background=[("active", LINE)])
        style.configure("Accent.TButton", background=BLUE, foreground="white", font=bold, padding=(14, 7),
                        bordercolor=BLUE)
        style.map("Accent.TButton", background=[("disabled", "#a9c7ee"), ("active", BLUE_DARK)],
                  foreground=[("disabled", "white")])
        style.configure("TCheckbutton", background=BG, indicatorbackground="white", indicatorforeground=BLUE,
                        indicatormargin=(0, 0, 6, 0), indicatorsize=int(root.winfo_fpixels("0.3c")))
        style.map("TCheckbutton", indicatorbackground=[("selected", "white")])
        style.configure("Horizontal.TScale", background=BLUE, troughcolor=LINE, bordercolor=BLUE,
                        lightcolor=BLUE, darkcolor=BLUE, gripcount=0, sliderthickness=12)
        style.map("Horizontal.TScale", background=[("active", BLUE_DARK)])
        style.map("TCombobox", fieldbackground=[("readonly", "white")], background=[("readonly", PANEL)])
        style.configure("TEntry", fieldbackground="white", padding=2)
        style.configure("Horizontal.TProgressbar", background=BLUE, troughcolor=PANEL, bordercolor=PANEL,
                        lightcolor=BLUE, darkcolor=BLUE)
        # row height in screen units: the default is too small with display scaling
        style.configure("Treeview", rowheight=int(root.winfo_fpixels("0.5c")), fieldbackground=BG)
        style.configure("Treeview.Heading", background=PANEL, font=bold)

    # ---- left: inputs ----------------------------------------------------------------
    def build_inputs(self, left: ttk.Frame) -> None:
        root = self.root
        width = root.winfo_fpixels("8.6c")
        ttk.Label(left, text="Jumping leg designer", style="Title.TLabel").grid(row=0, column=0, sticky="w")
        ttk.Label(left, text="Choose the motor and design the four-bar leg of a jumping robot.",
                  style="Muted.TLabel", wraplength=width).grid(row=1, column=0, sticky="w", pady=(0, 8))

        self.tabs = ttk.Notebook(left)
        self.tabs.grid(row=2, column=0, sticky="ew")
        target_tab = ttk.Frame(self.tabs, padding=(10, 6, 10, 10))
        motor_tab = ttk.Frame(self.tabs, padding=(10, 6, 10, 10))
        self.tabs.add(target_tab, text="Target jump  ->  motor + leg")
        self.tabs.add(motor_tab, text="Given motor  ->  leg")

        self.target_values = self.fields(target_tab, TARGET_FIELDS, self.update_screen)
        self.robust = tk.BooleanVar(value=True)
        ttk.Checkbutton(target_tab, text="Margins on every design rule (to survive the tolerances)",
                        variable=self.robust, command=self.update_screen).grid(row=20, column=0, sticky="w",
                                                                              pady=(8, 0))
        self.motor_values = self.fields(motor_tab, MOTOR_FIELDS, self.update_prediction, data_ranges=True)
        self.motor_robust = tk.BooleanVar(value=False)
        ttk.Checkbutton(motor_tab, text="Margins on every design rule (to survive the tolerances)",
                        variable=self.motor_robust).grid(row=20, column=0, sticky="w", pady=(8, 0))
        ttk.Label(motor_tab, text="Tolerances checked: +-0.5 mm, +-1 deg.", style="Muted.TLabel").grid(
            row=21, column=0, sticky="w")

        estimate = ttk.Frame(left, style="Panel.TFrame", padding=(10, 8))
        estimate.grid(row=3, column=0, sticky="ew", pady=(10, 0))
        ttk.Label(estimate, text="INSTANT ESTIMATE  (surrogate model, no optimization)",
                  style="PanelMuted.TLabel").grid(row=0, column=0, sticky="w")
        self.estimate = ttk.Label(estimate, text="", style="Panel.TLabel", wraplength=width - 20, justify="left")
        self.estimate.grid(row=1, column=0, sticky="w", pady=(3, 0))
        self.tabs.bind("<<NotebookTabChanged>>", lambda _event: self.show_estimate())

        self.run_button = ttk.Button(left, text="Design the leg", style="Accent.TButton", command=self.start)
        self.run_button.grid(row=4, column=0, sticky="ew", pady=(12, 0))
        ttk.Label(left, text="Optimizes the leg with the full simulation and checks it against manufacturing "
                             "errors: 2 to 3 minutes with 16 processes.", style="Muted.TLabel", wraplength=width).grid(
            row=5, column=0, sticky="w", pady=(3, 0))
        self.progress = ttk.Progressbar(left, mode="determinate")
        self.progress.grid(row=6, column=0, sticky="ew", pady=(6, 0))
        self.progress.grid_remove()                     # shown while working
        self.status = ttk.Label(left, text="", style="Muted.TLabel", wraplength=width)
        self.status.grid(row=7, column=0, sticky="w")

        ttk.Separator(left).grid(row=8, column=0, sticky="ew", pady=10)
        ttk.Label(left, text="Open a design (instant, no optimization)", style="Section.TLabel").grid(
            row=9, column=0, sticky="w")
        self.gallery = {label: ROOT / path for label, path in GALLERY if (ROOT / path).exists()}
        row = ttk.Frame(left)
        row.grid(row=10, column=0, sticky="ew", pady=(4, 0))
        self.choice = tk.StringVar(value=next(iter(self.gallery), ""))
        ttk.Combobox(row, textvariable=self.choice, values=list(self.gallery), state="readonly",
                     width=34).pack(side="left", fill="x", expand=True)
        ttk.Button(row, text="Show", command=self.open_gallery).pack(side="left", padx=(6, 0))
        row = ttk.Frame(left)
        row.grid(row=11, column=0, sticky="ew", pady=(6, 0))
        ttk.Button(row, text="Open file...", command=self.open_file).pack(side="left")
        self.save_button = ttk.Button(row, text="Save design...", command=self.save, state="disabled")
        self.save_button.pack(side="left", padx=6)

    def fields(self, parent: ttk.Frame, fields, on_change, data_ranges: bool = False) -> dict:
        """A slider and a typed value per input. The values live in DoubleVars
        (`values[name]`); the slider and the box follow them."""
        values = {}
        parent.columnconfigure(0, weight=1)
        for i, (name, label, unit, (low, high), step, start) in enumerate(fields):
            var = values[name] = tk.DoubleVar(value=start)
            digits = max(0, -int(np.floor(np.log10(step) + 1e-9)))
            text = tk.StringVar(value=f"{start:.{digits}f}")
            var.trace_add("write", lambda *_args, var=var, text=text, digits=digits:
                          text.set(f"{self.number(var):.{digits}f}"))
            head = ttk.Frame(parent)
            head.grid(row=2 * i, column=0, sticky="ew", pady=(6, 0))
            ttk.Label(head, text=label).pack(side="left")
            if data_ranges and name in INPUT_RANGES:
                ttk.Label(head, text="  data {:g}-{:g}".format(*INPUT_RANGES[name]),
                          style="Muted.TLabel").pack(side="left")
            ttk.Label(head, text=unit, style="Muted.TLabel", width=6).pack(side="right")
            entry = ttk.Entry(head, textvariable=text, width=7, justify="right")
            entry.pack(side="right", padx=(0, 4))

            def typed(_event, var=var, text=text, low=low, high=high):
                try:
                    var.set(min(max(float(text.get()), low), high))
                except ValueError:
                    var.set(var.get())          # back to the last good value
                on_change()
            entry.bind("<Return>", typed)
            entry.bind("<FocusOut>", typed)

            def slid(value, var=var, step=step):
                var.set(round(float(value) / step) * step)
                on_change()
            ttk.Scale(parent, from_=low, to=high, variable=var, command=slid).grid(
                row=2 * i + 1, column=0, sticky="ew")
        return values

    @staticmethod
    def number(var: tk.DoubleVar) -> float:
        try:
            return float(var.get())
        except (ValueError, tk.TclError):
            return float("nan")

    def read(self, values: dict) -> dict:
        return {name: self.number(var) for name, var in values.items()}

    def target_mode(self) -> bool:
        return self.tabs.index(self.tabs.select()) == 0

    # ---- right: pages ------------------------------------------------------------------
    def build_pages(self, right: ttk.Frame) -> None:
        from matplotlib.figure import Figure

        root = self.root
        self.pages = ttk.Notebook(right)
        self.pages.grid(row=0, column=0, sticky="nsew")
        right.rowconfigure(0, weight=1)
        right.columnconfigure(0, weight=1)
        leg_page = ttk.Frame(self.pages, padding=10)
        screen_page = ttk.Frame(self.pages, padding=10)
        report_page = ttk.Frame(self.pages, padding=10)
        self.pages.add(leg_page, text="Leg & jump")
        self.pages.add(screen_page, text="Motor screening")
        self.pages.add(report_page, text="Report")

        # leg & jump: key numbers, then the player
        cards = ttk.Frame(leg_page)
        cards.grid(row=0, column=0, sticky="ew")
        self.title = ttk.Label(cards, text="No design yet", style="Section.TLabel")
        self.title.grid(row=0, column=0, columnspan=4, sticky="w", pady=(0, 6))
        self.cards = {}
        for i, name in enumerate(("Motor", "Jump height", "Stroke", "Manufacturing")):
            card = ttk.Frame(cards, style="Panel.TFrame", padding=(10, 6))
            card.grid(row=1, column=i, sticky="nsew", padx=(0 if i == 0 else 6, 0))
            cards.columnconfigure(i, weight=1, uniform="cards")
            ttk.Label(card, text=name.upper(), style="PanelMuted.TLabel").grid(row=0, column=0, sticky="w")
            value = ttk.Label(card, text="-", style="Value.TLabel")
            value.grid(row=1, column=0, sticky="w")
            note = ttk.Label(card, text="", style="PanelMuted.TLabel")
            note.grid(row=2, column=0, sticky="w")
            self.cards[name] = (value, note, card)
        self.check_button = ttk.Button(self.cards["Manufacturing"][2], text="Check now (15 s)",
                                       style="Panel.TButton", command=self.check_tolerances)
        self.player = JumpPlayer(root, leg_page)

        # motor screening: chart and table
        self.screen_figure = Figure(facecolor=BG)
        self.screen_canvas = fixed_canvas(root, screen_page, self.screen_figure, "14c", "7.2c", self.draw_screen)
        self.screen_canvas.get_tk_widget().grid(row=0, column=0, columnspan=2, sticky="n")
        columns = ("motor", "torque", "speed", "mass", "jump", "lowest", "passes")
        titles = ("motor", "torque", "speed", "mass", "predicted", "lowest", "passes")
        self.table = ttk.Treeview(screen_page, columns=columns, show="headings", height=9)
        for column, title in zip(columns, titles):
            self.table.heading(column, text=title)
            self.table.column(column, width=int(root.winfo_fpixels("1.9c")), anchor="e")
        self.table.tag_configure("fails", foreground=MUTED)
        self.table.tag_configure("chosen", background="#e3eefc")
        self.table.grid(row=1, column=0, sticky="ew", pady=(8, 0))
        scroll = ttk.Scrollbar(screen_page, orient="vertical", command=self.table.yview)
        scroll.grid(row=1, column=1, sticky="ns", pady=(8, 0))
        self.table.configure(yscrollcommand=scroll.set)

        # report
        self.result_text = tk.Text(report_page, width=86, height=40, relief="flat", background=BG,
                                   font=("Consolas", 9), wrap="none", highlightthickness=0)
        self.result_text.grid(row=0, column=0, sticky="nsew")
        report_page.rowconfigure(0, weight=1)
        report_page.columnconfigure(0, weight=1)

    # ---- instant answers of the surrogate --------------------------------------------
    def update_screen(self) -> None:
        v = self.read(self.target_values)
        if not min(v["target_mm"], v["body_mass"], v["size_scale"]) > 0:
            return
        self.screen = screen_motors(v["target_mm"] / 1000, v["body_mass"], v["size_scale"], self.catalog,
                                    robust=self.robust.get())
        self.table.delete(*self.table.get_children())
        chosen = next((row for row in self.screen if row["passes"]), None)
        for row in self.screen:
            m = row["motor"]
            tags = ("chosen",) if row is chosen else () if row["passes"] else ("fails",)
            self.table.insert("", "end", tags=tags, values=(
                m["name"], f"{m['stall_torque']:.3g} N m", f"{m['no_load_speed']:g} rad/s", f"{m['mass']:.2f} kg",
                f"{1000 * row['expected']:.1f} mm", f"{1000 * row['lowest']:.1f} mm",
                "yes" if row["passes"] else "no"))
        self.draw_screen()
        self.show_estimate()

    def update_prediction(self) -> None:
        try:
            robot = Robot(**self.read(self.motor_values))
        except (TypeError, ValueError):
            self.prediction = None
        else:
            self.prediction = predict(robot)
        self.show_estimate()

    def show_estimate(self) -> None:
        if self.target_mode():
            v = self.read(self.target_values)
            passing = [row for row in self.screen if row["passes"]]
            if not passing:
                text = ("No motor of the catalog reaches the target: lower it, lighten the body or enlarge "
                        "the leg.")
            else:
                best = passing[0]
                text = (f"Lightest motor that reaches {v['target_mm']:.0f} mm: {best['motor']['name']} "
                        f"({best['motor']['mass']:.2f} kg)\n"
                        f"predicted jump {1000 * best['expected']:.0f} mm ({1000 * best['lowest']:.0f} mm if off by "
                        f"{100 * best['safety']:.1f} %); the simulation decides\n"
                        f"{len(passing)} of {len(self.screen)} motors pass (page 'Motor screening')")
        elif self.prediction is None:
            text = "Enter positive numbers."
        else:
            p = self.prediction
            text = (f"Jump height {1000 * p['height']:.1f} mm"
                    + (f"\n(largest error on 8 test robots: {100 * p['expected_error']['max_abs']:.1f} %)"
                       if p.get("expected_error") else "")
                    + f"\nstroke {1000 * p['stroke']:.0f} mm, peak motor power {p['peak_power']:.1f} W"
                    + f"\npower limit of any leg {1000 * p['power_limited_height']:.0f} mm")
            if p["outside_data"]:
                text += "\n! outside the data: " + ", ".join(p["outside_data"]) + " (extrapolation)"
        self.estimate.configure(text=text)

    def draw_screen(self) -> None:
        """Predicted jump of every catalog motor against its mass, down to the
        model's largest error, and the target."""
        fig = self.screen_figure
        fig.clear()
        if not self.screen:
            self.screen_canvas.draw()
            return
        ax = fig.add_subplot(111)
        target = self.number(self.target_values["target_mm"])
        chosen = next((row for row in self.screen if row["passes"]), None)
        for row in self.screen:
            x, y, low = row["motor"]["mass"], 1000 * row["expected"], 1000 * row["lowest"]
            color = BLUE if row["passes"] else "#b5bac1"
            ax.plot([x, x], [low, y], color=color, lw=1.0, alpha=0.7)
            ax.plot(x, y, "o", color=color if row["passes"] else BG, markeredgecolor=color, ms=4.5)
        if chosen is not None:
            x, y = chosen["motor"]["mass"], 1000 * chosen["expected"]
            ax.plot(x, y, "o", ms=11, markerfacecolor="none", markeredgecolor=INK, mew=1.2)
            ax.annotate(f"{chosen['motor']['name']}: lightest that passes", (x, y), xytext=(-8, 10),
                        textcoords="offset points", fontsize=8, color=INK, ha="right")
        ax.axhline(target, color=RED, lw=1.2, ls="--")
        ax.text(ax.get_xlim()[1], target, f"target {target:.0f} mm ", color=RED, va="bottom", ha="right",
                fontsize=8)
        ax.set_xlabel("motor mass [kg]")
        ax.set_ylabel("predicted jump [mm]")
        ax.set_title("Every motor of the catalog (filled: passes; line: down to the model's largest error)",
                     fontsize=8, color=MUTED)
        fig.tight_layout()
        self.screen_canvas.draw()

    # ---- the design shown -----------------------------------------------------------
    def show_design(self, result: dict, prediction: dict | None, label: str, text: str) -> None:
        self.current = {"result": result, "prediction": prediction, "label": label}
        self.result_text.delete("1.0", "end")
        self.result_text.insert("end", text)
        self.save_button.configure(state="normal")
        record = result["record"]
        if not record["feasible"]:
            self.title.configure(text=f"{label}: no feasible design found")
            self.player.blank("No feasible design found")
            self.pages.select(2)
            return
        m = record["metrics"]
        motor_model = result["evaluation"].leg.motor
        torque, speed = motor_model.stall_torque, motor_model.no_load_speed
        motor = result.get("motor")
        self.title.configure(text=label)
        self.set_card("Motor", motor["name"] if motor else f"{torque:.3g} N m",
                      (f"{torque:.3g} N m, {speed:g} rad/s, {motor['mass']:.2f} kg" if motor
                       else f"{speed:g} rad/s, peak power {torque * speed / 4:.0f} W"))
        self.set_card("Jump height", f"{1000 * m['height']:.1f} mm", f"robot {m['total_mass']:.2f} kg")
        spring = bool(record.get("spring"))
        self.set_card("Stroke", f"{1000 * m['stance_rise']:.0f} mm",
                      "spring wound up before the jump" if spring
                      else f"{100 * m['fraction_of_ideal']:.1f} % of the ideal" if "fraction_of_ideal" in m else "")
        self.show_tolerance()
        self.pages.select(0)
        self.player.load(result["evaluation"], "push\n(motor + spring)" if spring else "push\n(motor)")

    def set_card(self, name: str, value: str, note: str, color: str = INK) -> None:
        self.cards[name][0].configure(text=value, foreground=color)
        self.cards[name][1].configure(text=note)

    def show_tolerance(self) -> None:
        check = self.current["result"].get("tolerance")
        self.check_button.grid_forget()
        if check is None:
            self.set_card("Manufacturing", "not checked", "", MUTED)
            self.check_button.grid(row=3, column=0, sticky="w")
        elif check["passes"]:
            self.set_card("Manufacturing", "buildable", f"all {check['corners']} corners meet the rules", GREEN)
        else:
            failing = check["corners_breaking_a_limit"] + check["unbuildable_corners"]
            self.set_card("Manufacturing", "breaks rules", f"{failing} of {check['corners']} corners fail", RED)

    def open_gallery(self) -> None:
        path = self.gallery.get(self.choice.get())
        if path is not None:
            self.open_path(path, self.choice.get())

    def open_file(self) -> None:
        path = filedialog.askopenfilename(title="Open a design", initialdir=ROOT / "results",
                                          filetypes=[("design", "*.json")])
        if path:
            self.open_path(Path(path))

    def open_path(self, path: Path, label: str | None = None) -> None:
        try:
            design = load_design(path)
        except (OSError, KeyError, ValueError) as error:
            messagebox.showerror("Open a design", f"{path}:\n{error}")
            return
        label = label or design["label"]
        self.show_design(design["result"], design["prediction"], label, design_text(label, design["result"]))
        self.status.configure(text=f"opened {path.name}")

    # ---- work in a background thread ------------------------------------------------
    def run_in_background(self, work, busy_text: str) -> None:
        def run() -> None:
            try:
                self.messages.put(("done", work()))
            except Exception as error:     # shown in the window instead of lost in the thread
                self.messages.put(("error", repr(error)))

        self.busy = True
        self.run_button.configure(state="disabled")
        self.check_button.configure(state="disabled")
        self.progress.configure(value=0, maximum=1)
        self.progress.grid()
        self.status.configure(text=busy_text)
        threading.Thread(target=run, daemon=True).start()
        self.root.after(200, self.poll)

    def start(self) -> None:
        progress = lambda g, n, best: self.messages.put(("progress", g, n, best))
        log = lambda text: self.messages.put(("log", text))
        if self.target_mode():
            v = self.read(self.target_values)
            robust = self.robust.get()

            def work():
                return ("inverse", design_for_target(
                    v["target_mm"] / 1000, v["body_mass"], v["size_scale"], self.catalog, robust=robust,
                    length_tolerance=v["length_tolerance_mm"] / 1000, angle_tolerance_deg=v["angle_tolerance_deg"],
                    progress=progress, log=log))
        else:
            try:
                robot = Robot(**self.read(self.motor_values))
            except (TypeError, ValueError):
                messagebox.showerror("Input", "Enter positive numbers.")
                return
            robust = self.motor_robust.get()

            def work():
                log("optimizing the leg ...")
                result = optimize_leg(robot, robust=robust, progress=progress)
                if result["record"]["feasible"]:
                    log("checking manufacturing errors ...")
                    result["tolerance"] = tolerance_check(result)
                return ("forward", robot, predict(robot), result)
        self.run_in_background(work, "starting ...")

    def check_tolerances(self) -> None:
        if self.current is None:
            return
        result = self.current["result"]
        self.run_in_background(lambda: ("tolerance", result, tolerance_check(result)),
                               "checking manufacturing errors (+-0.5 mm, +-1 deg) ...")

    def poll(self) -> None:
        finished = False
        while not self.messages.empty():
            message = self.messages.get()
            if message[0] == "progress":
                _, generation, total, best = message
                self.progress.configure(value=generation, maximum=total)
                state = f"best jump so far {-1000 * best:.1f} mm" if best <= 0 else "no feasible design yet"
                self.status.configure(text=f"generation {generation}/{total}: {state}")
            elif message[0] == "log":
                self.status.configure(text=message[1])
            elif message[0] == "done":
                self.finish(message[1])
                finished = True
            else:
                messagebox.showerror("Design failed", message[1])
                self.status.configure(text="failed")
                finished = True
        if finished:
            self.busy = False
            self.progress.grid_remove()
            self.run_button.configure(state="normal")
            self.check_button.configure(state="normal")
        else:
            self.root.after(200, self.poll)

    def finish(self, outcome: tuple) -> None:
        kind = outcome[0]
        if kind == "tolerance":
            _, result, check = outcome
            result["tolerance"] = check
            if self.current is not None and self.current["result"] is result:
                self.show_tolerance()
                self.result_text.insert("end", "\n\n" + "\n".join(tolerance_lines(check)))
            self.status.configure(text="manufacturing errors checked")
            return
        if kind == "inverse":
            inverse = outcome[1]
            text = report_inverse(inverse)
            if inverse["result"] is None:
                self.result_text.delete("1.0", "end")
                self.result_text.insert("end", text)
                self.pages.select(2)
                self.status.configure(text="no motor of the catalog reaches the target")
                return
            result = inverse["result"]
            label = (f"Design for {1000 * inverse['target']:.0f} mm with a {inverse['body_mass']:g} kg body "
                     f"(motor {inverse['motor']['name']})")
            self.show_design(result, inverse["prediction"], label, text)
        else:
            _, robot, prediction, result = outcome
            text = report(robot, prediction, result)
            if "tolerance" in result:
                text += "\n\n" + "\n".join(tolerance_lines(result["tolerance"]))
            label = f"Design for {robot.stall_torque:g} N m, {robot.no_load_speed:g} rad/s, {robot.trunk_mass:g} kg"
            self.show_design(result, prediction, label, text)
        self.status.configure(text=f"done: {result['record']['elapsed']:.0f} s of optimization")

    def save(self) -> None:
        if self.current is None:
            return
        folder = filedialog.askdirectory(title="Folder for design.json, leg.png and jump.gif")
        if not folder:
            return
        self.status.configure(text="saving (the animation takes a few seconds) ...")
        self.root.update_idletasks()
        paths = save(self.current["result"], self.current["prediction"], Path(folder))
        self.status.configure(text=f"saved {len(paths)} files to {folder}")


def main() -> None:
    sharp_text_on_windows()
    root = tk.Tk()
    DesignApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
