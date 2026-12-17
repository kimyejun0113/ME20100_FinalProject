"""Window for the design tool (tkinter, part of the Python standard library).

    python -m linkjump.app

Two tabs, the same pipeline as `python -m linkjump.design`:

* "Target jump": the jump height to reach, the body mass without motor, the
  leg size and the manufacturing tolerances. While a value changes, the
  surrogate model screens the motor catalog (configs/motors.json) and the
  chart shows the predicted jump of every motor against the target.
  "Design" optimizes the leg for the lightest motor that passes and checks it
  against manufacturing errors (a few minutes).
* "Given motor": the motor, the body mass and the leg size; the predicted
  jump updates at once; "Optimize" designs the leg for this motor.

The result (leg drawing, design, tolerance check) appears on the right;
"Save..." writes design.json, leg.png and jump.gif into a folder. All
computations are in linkjump/design.py (tested there); this file is only the
window.
"""

from __future__ import annotations

import queue
import threading
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

from .dataset import INPUT_RANGES
from .design import (Robot, design_for_target, draw_design, load_catalog, optimize_leg, predict, report,
                     report_inverse, save, screen_motors, tolerance_check, tolerance_lines)

# (name, label, slider range, resolution, start value)
TARGET_FIELDS = (
    ("target_mm", "Jump height to reach [mm]", (10.0, 250.0), 1.0, 100.0),
    ("body_mass", "Body mass without motor [kg]", (0.3, 2.5), 0.05, 0.85),
    ("size_scale", "Leg size (1 = 150 x 300 mm)", (0.5, 1.6), 0.05, 1.0),
    ("length_tolerance_mm", "Length tolerance [+- mm]", (0.0, 1.0), 0.1, 0.5),
    ("angle_tolerance_deg", "Angle tolerance [+- deg]", (0.0, 2.0), 0.1, 1.0),
)
# The slider ranges are a bit wider than the data of the surrogate model, so
# extrapolation can be tried (the prediction then says so).
MOTOR_FIELDS = (
    ("stall_torque", "Motor stall torque [N m]", (0.5, 6.0), 0.05, 2.0),
    ("no_load_speed", "Motor no-load speed [rad/s]", (5.0, 60.0), 0.5, 20.0),
    ("trunk_mass", "Body mass with motor [kg]", (0.3, 3.0), 0.05, 1.0),
    ("size_scale", "Leg size (1 = 150 x 300 mm)", (0.4, 1.8), 0.05, 1.0),
)
BLUE, GRAY, RED = "#2a6fdb", "#9aa0a6", "#d93025"


def sharp_text_on_windows() -> None:
    """Without this, Windows with display scaling draws the window blurred."""
    try:
        import ctypes
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except (AttributeError, OSError):
        pass    # not Windows, or an old version


class DesignApp:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        root.title("Jumping leg design tool")
        self.messages: queue.Queue = queue.Queue()
        self.catalog = load_catalog()
        self.result = self.result_prediction = None
        self.prediction = None
        self.screen = []
        self.busy = False

        left = ttk.Frame(root, padding=10)
        left.grid(row=0, column=0, sticky="ns")
        self.tabs = ttk.Notebook(left)
        self.tabs.grid(row=0, column=0, sticky="nw")
        target_tab = ttk.Frame(self.tabs, padding=8)
        motor_tab = ttk.Frame(self.tabs, padding=8)
        self.tabs.add(target_tab, text="Target jump  ->  motor + leg")
        self.tabs.add(motor_tab, text="Given motor  ->  leg")
        self.tabs.bind("<<NotebookTabChanged>>", lambda _e: self.refresh())

        self.target_values = self._fields(target_tab, TARGET_FIELDS, self.update_screen)
        self.robust = tk.BooleanVar(value=True)
        ttk.Checkbutton(target_tab, text="Margins on every design rule against manufacturing errors",
                        variable=self.robust, command=self.update_screen).grid(row=20, column=0, columnspan=3,
                                                                              sticky="w", pady=(4, 0))
        ttk.Label(target_tab, text="Screening of the motor catalog by the surrogate (instant)",
                  font=("TkDefaultFont", 10, "bold")).grid(row=21, column=0, columnspan=3, sticky="w", pady=(8, 2))
        # row height in screen units: the default is too small with display scaling
        ttk.Style(root).configure("Treeview", rowheight=int(root.winfo_fpixels("0.5c")))
        columns = ("motor", "mass", "jump", "lowest", "passes")
        self.table = ttk.Treeview(target_tab, columns=columns, show="headings", height=7)
        for column, title, width in zip(columns, ("motor", "motor mass", "predicted", "lowest", "passes"),
                                        ("2.2c", "2.2c", "2.2c", "2.2c", "1.6c")):
            self.table.heading(column, text=title)
            self.table.column(column, width=int(root.winfo_fpixels(width)), anchor="e")
        self.table.grid(row=22, column=0, columnspan=3, sticky="w")
        self.screen_text = ttk.Label(target_tab, text="", foreground="gray", wraplength=root.winfo_fpixels("9c"))
        self.screen_text.grid(row=23, column=0, columnspan=3, sticky="w")

        self.motor_values = self._fields(motor_tab, MOTOR_FIELDS, self.update_prediction, data_ranges=True)
        self.motor_robust = tk.BooleanVar(value=False)
        ttk.Checkbutton(motor_tab, text="Margins on every design rule against manufacturing errors",
                        variable=self.motor_robust).grid(row=20, column=0, columnspan=3, sticky="w", pady=(4, 0))
        ttk.Label(motor_tab, text="Prediction (instant)", font=("TkDefaultFont", 10, "bold")).grid(
            row=21, column=0, columnspan=3, sticky="w", pady=(8, 2))
        self.prediction_text = tk.Text(motor_tab, width=52, height=8, relief="flat", background=root.cget("bg"),
                                       font=("Consolas", 9))
        self.prediction_text.grid(row=22, column=0, columnspan=3, sticky="w")

        buttons = ttk.Frame(left)
        buttons.grid(row=1, column=0, sticky="w", pady=(8, 2))
        self.run_button = ttk.Button(buttons, text="Design (optimize + check)", command=self.start)
        self.run_button.grid(row=0, column=0)
        self.save_button = ttk.Button(buttons, text="Save...", command=self.save, state="disabled")
        self.save_button.grid(row=0, column=1, padx=6)
        self.progress = ttk.Progressbar(left, length="9c", mode="determinate")
        self.progress.grid(row=2, column=0, sticky="w", pady=4)
        self.status = ttk.Label(left, text="", foreground="gray", wraplength=root.winfo_fpixels("9c"))
        self.status.grid(row=3, column=0, sticky="w")

        right = ttk.Frame(root, padding=10)
        right.grid(row=0, column=1, sticky="nsew")
        root.columnconfigure(1, weight=1)
        root.rowconfigure(0, weight=1)
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        from matplotlib.figure import Figure
        self.figure = Figure(figsize=(3.4, 4.0))
        self.canvas = FigureCanvasTkAgg(self.figure, master=right)
        # Fixed size in centimetres, so the window looks the same at any display
        # scaling. Matplotlib resizes the canvas for the display when it is
        # shown (<Map>); this handler runs after it and sets the size back.
        widget = self.canvas.get_tk_widget()
        size = {"width": root.winfo_fpixels("9c"), "height": root.winfo_fpixels("10c")}
        widget.configure(**size)

        def keep_size() -> None:
            widget.configure(**size)
            self.figure.set_size_inches(size["width"] / self.figure.dpi, size["height"] / self.figure.dpi,
                                        forward=False)
            self.refresh_figure()
        widget.bind("<Map>", lambda _event: root.after(100, keep_size), add="+")
        widget.grid(row=0, column=0, sticky="n")
        self.result_text = tk.Text(right, width=60, height=34, relief="flat", background=root.cget("bg"),
                                   font=("Consolas", 8))
        self.result_text.grid(row=0, column=1, sticky="n", padx=(10, 0))
        self.update_prediction()
        self.update_screen()

    def _fields(self, parent, fields, on_change, data_ranges: bool = False) -> dict:
        values = {}
        for row, (name, label, (low, high), step, start) in enumerate(fields):
            values[name] = tk.DoubleVar(value=start)
            ttk.Label(parent, text=label).grid(row=2 * row, column=0, columnspan=3, sticky="w")
            tk.Scale(parent, from_=low, to=high, resolution=step, orient="horizontal", length="6c",
                     variable=values[name], showvalue=False,
                     command=lambda _value: on_change()).grid(row=2 * row + 1, column=0, sticky="w")
            entry = ttk.Entry(parent, width=7, textvariable=values[name])
            entry.grid(row=2 * row + 1, column=1, padx=4)
            entry.bind("<Return>", lambda _event: on_change())
            entry.bind("<FocusOut>", lambda _event: on_change())
            if data_ranges and name in INPUT_RANGES:
                ttk.Label(parent, text="data {:g}-{:g}".format(*INPUT_RANGES[name]), foreground="gray").grid(
                    row=2 * row + 1, column=2, sticky="w")
        return values

    @staticmethod
    def _read(values: dict) -> dict | None:
        try:
            return {name: float(var.get()) for name, var in values.items()}
        except (ValueError, tk.TclError):
            return None

    def target_mode(self) -> bool:
        return self.tabs.index(self.tabs.select()) == 0

    def refresh(self) -> None:
        self.run_button.configure(text="Design (optimize + check)" if self.target_mode() else "Optimize + check")
        self.refresh_figure()

    # ---- instant answers of the surrogate ------------------------------------------
    def update_screen(self) -> None:
        v = self._read(self.target_values)
        if v is None or min(v["target_mm"], v["body_mass"], v["size_scale"]) <= 0:
            return
        self.screen = screen_motors(v["target_mm"] / 1000, v["body_mass"], v["size_scale"], self.catalog,
                                    robust=self.robust.get())
        self.table.delete(*self.table.get_children())
        for row in self.screen:
            self.table.insert("", "end", values=(row["motor"]["name"], f"{row['motor']['mass']:.2f} kg",
                                                 f"{1000 * row['expected']:.1f} mm", f"{1000 * row['lowest']:.1f} mm",
                                                 "yes" if row["passes"] else "no"))
        passing = [r for r in self.screen if r["passes"]]
        self.screen_text.configure(text=(
            f"{len(passing)} of {len(self.screen)} motors reach {v['target_mm']:.0f} mm even if the prediction is "
            f"off by its largest error on unseen robots; lightest: {passing[0]['motor']['name']}."
            if passing else "No motor of the catalog reaches the target: lower it, lighten the body or "
                            "enlarge the leg."))
        if not self.busy and self.result is None:
            self.refresh_figure()

    def update_prediction(self) -> None:
        v = self._read(self.motor_values)
        self.prediction_text.delete("1.0", "end")
        try:
            robot = Robot(**v)
        except (TypeError, ValueError):
            self.prediction_text.insert("end", "Enter positive numbers.")
            return
        p = predict(robot)
        self.prediction = p
        lines = [f"peak motor power         {p['peak_power']:6.1f} W",
                 f"jump height              {1000 * p['height']:6.1f} mm",
                 f"stroke                   {1000 * p['stroke']:6.1f} mm",
                 f"leverage at take-off     {1000 * p['takeoff_leverage']:6.1f} mm/rad",
                 f"power limit (any leg)    {1000 * p['power_limited_height']:6.1f} mm"]
        if p.get("expected_error"):
            e = p["expected_error"]
            lines.append(f"error on unseen robots   {100 * e['mean_abs']:4.1f} % mean, {100 * e['max_abs']:.1f} % max")
        if p["outside_data"]:
            lines.append("! outside the data: " + ", ".join(p["outside_data"]))
        self.prediction_text.insert("end", "\n".join(lines))

    # ---- figure --------------------------------------------------------------------
    def refresh_figure(self) -> None:
        self.figure.clear()
        if self.result is not None and self.result["record"]["feasible"]:
            draw_design(self.result["evaluation"], BLUE, fig=self.figure)
        elif self.target_mode() and self.screen:
            self.draw_screen()
        else:
            ax = self.figure.add_subplot(111)
            ax.axis("off")
            ax.text(0.5, 0.5, "Press 'Optimize + check'\nto design the leg", ha="center", va="center", color="gray")
        self.canvas.draw()

    def draw_screen(self) -> None:
        """Predicted jump of every catalog motor against its mass, with the
        band of the model's largest error, and the target."""
        ax = self.figure.add_subplot(111)
        target = self.target_values["target_mm"].get()
        for row in self.screen:
            x, y, low = row["motor"]["mass"], 1000 * row["expected"], 1000 * row["lowest"]
            color = BLUE if row["passes"] else GRAY
            ax.plot([x, x], [low, y], color=color, lw=1.0, alpha=0.6)
            ax.plot(x, y, "o", color=color, ms=4)
        ax.axhline(target, color=RED, lw=1.2, ls="--")
        ax.text(ax.get_xlim()[0], target, " target", color=RED, va="bottom", fontsize=8)
        ax.set_xlabel("motor mass [kg]")
        ax.set_ylabel("predicted jump [mm]")
        ax.set_title("Motor catalog, predicted by the surrogate\n(line: down to its largest error)", fontsize=9)
        self.figure.tight_layout()

    # ---- optimization in a background thread ----------------------------------------
    def start(self) -> None:
        progress = lambda g, n, best: self.messages.put(("progress", g, n, best))
        log = lambda text: self.messages.put(("log", text))
        if self.target_mode():
            v = self._read(self.target_values)
            if v is None:
                messagebox.showerror("Input", "Enter numbers.")
                return

            def work():
                return ("inverse", design_for_target(
                    v["target_mm"] / 1000, v["body_mass"], v["size_scale"], self.catalog, robust=self.robust.get(),
                    length_tolerance=v["length_tolerance_mm"] / 1000, angle_tolerance_deg=v["angle_tolerance_deg"],
                    progress=progress, log=log))
        else:
            try:
                robot = Robot(**self._read(self.motor_values))
            except (TypeError, ValueError):
                messagebox.showerror("Input", "Enter positive numbers.")
                return
            robust = self.motor_robust.get()

            def work():
                log("optimizing ...")
                result = optimize_leg(robot, robust=robust, progress=progress)
                if result["record"]["feasible"]:
                    log("checking manufacturing errors ...")
                    result["tolerance"] = tolerance_check(result)
                return ("forward", robot, predict(robot), result)

        def run() -> None:
            try:
                self.messages.put(("done", work()))
            except Exception as error:     # shown in the window instead of lost in the thread
                self.messages.put(("error", repr(error)))

        self.busy = True
        self.result = None
        self.run_button.configure(state="disabled")
        self.save_button.configure(state="disabled")
        self.progress.configure(value=0, maximum=1)
        self.result_text.delete("1.0", "end")
        threading.Thread(target=run, daemon=True).start()
        self.root.after(200, self.poll)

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
                self.result_text.insert("end", message[1] + "\n")
                self.status.configure(text=message[1])
            elif message[0] == "done":
                self.show(message[1])
                finished = True
            else:
                messagebox.showerror("Design failed", message[1])
                self.status.configure(text="failed")
                finished = True
        if finished:
            self.busy = False
            self.run_button.configure(state="normal")
        else:
            self.root.after(200, self.poll)

    def show(self, outcome: tuple) -> None:
        if outcome[0] == "inverse":
            inverse = outcome[1]
            self.result, self.result_prediction = inverse["result"], inverse.get("prediction")
            text = report_inverse(inverse)
        else:
            _, robot, prediction, result = outcome
            self.result, self.result_prediction = result, prediction
            text = report(robot, prediction, result)
            if "tolerance" in result:
                text += "\n\n" + "\n".join(tolerance_lines(result["tolerance"]))
        self.result_text.delete("1.0", "end")
        self.result_text.insert("end", text)
        if self.result is not None and self.result["record"]["feasible"]:
            self.save_button.configure(state="normal")
            self.status.configure(text=f"done in {self.result['record']['elapsed']:.0f} s of optimization")
        else:
            self.status.configure(text="no design found")
        self.refresh_figure()

    def save(self) -> None:
        folder = filedialog.askdirectory(title="Folder for design.json, leg.png and jump.gif")
        if not folder:
            return
        self.status.configure(text="saving (the animation takes a few seconds)...")
        self.root.update_idletasks()
        paths = save(self.result, self.result_prediction, Path(folder))
        self.status.configure(text=f"saved {len(paths)} files to {folder}")


def main() -> None:
    sharp_text_on_windows()
    root = tk.Tk()
    DesignApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
