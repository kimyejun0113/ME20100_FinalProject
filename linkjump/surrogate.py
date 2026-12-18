"""Surrogate models: predict the optimized four-bar's jump without optimizing.

The complete program (simulation + design limits + differential evolution)
needs about a minute per robot on 16 processes. A designer who wants to know
"how high can a leg jump with this motor, this body and this much space?"
needs the answer at once, for many robots. Two kinds of model are fitted to
the optimized robots of `linkjump/dataset.py` and compared on robots they
have not seen.

1. Physics-based reduced model (3 constants).
   The point-mass theory of `theory.py` (an ideal transmission over a stroke
   s) with three facts about a real four-bar, each one constant fitted to the
   data:
     * the leg has mass:            M = m_trunk + mu * size_scale
     * its stroke is limited by the box ...           s_box   = c_box * size_scale
       ... and by how far a crank can turn at the leverage the motor needs at
       take-off (about 2 v / w0, v ~ power-limited speed):
                                                       s_crank = c_crank * 2 v_P / w0
       s = smooth minimum of the two
     * the linkage is not perfect:  h = eta * h_ideal(M, motor, s)
   mu is measured directly (leg mass / size); c_box, c_crank and eta are
   fitted by least squares on the logarithm of the jump height.

2. Data-driven models (no physics), on the logarithm of the inputs:
     power law: log h = a0 + sum a_i log x_i                       (5 coefficients)
     quadratic: power law + all squares and products of log x_i   (15 coefficients)
     neural network: small multilayer perceptron (scikit-learn), average of
       5 networks; size and regularization chosen by cross-validation on the
       training robots only (the test robots are never used for a choice)

Validation: the robots of the "test" set (inside the training ranges) and the
"extrapolation" set (one input outside its range). Error = relative error of
the predicted jump height.

    python -m linkjump.surrogate          # fit, validate, write results/surrogate/
"""

from __future__ import annotations

import argparse
import itertools
import json
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

from .dataset import BASELINE, DATA_FILE, INPUT_RANGES, INPUTS, ROOT, best_runs, load_runs
from .theory import PointMassRobot

MODEL_FILE = ROOT / "results" / "surrogate" / "model.json"
SMOOTH_MIN_POWER = 6.0     # how sharp the switch between the two stroke limits is
GRAVITY = 9.81


def smooth_min(a, b, k: float = SMOOTH_MIN_POWER):
    return (a ** -k + b ** -k) ** (-1.0 / k)


# ---- 1. physics-based reduced model -------------------------------------------
@dataclass
class PhysicsModel:
    mu: float = 0.047        # kg of leg per unit size_scale
    c_box: float = 0.17      # m of stroke per unit size_scale
    c_crank: float = 1.7     # rad: effective crank travel at the take-off leverage
    eta: float = 1.0         # height reached / height of the ideal transmission
    # relative errors on unseen robots, from the validation (set by load_physics_model)
    validation: dict | None = None

    name = "physics-based (3 constants)"

    def robot(self, x: dict) -> PointMassRobot:
        return PointMassRobot(x["trunk_mass"] + self.mu * x["size_scale"],
                              x["stall_torque"], x["no_load_speed"], GRAVITY)

    def stroke(self, x: dict) -> float:
        robot = self.robot(x)
        s_box = self.c_box * x["size_scale"]
        s_crank = self.c_crank * 2.0 * robot.power_limited_speed / x["no_load_speed"]
        return float(smooth_min(s_box, s_crank))

    def predict_one(self, x: dict) -> dict:
        robot = self.robot(x)
        stroke = self.stroke(x)
        ideal = robot.ideal_height(stroke)
        speed = robot.ideal_takeoff_speed(stroke)
        return {"height": self.eta * ideal, "stroke": stroke, "ideal_height": ideal,
                "power_limited_height": robot.power_limited_height, "total_mass": robot.mass,
                "takeoff_leverage": 2.0 * speed / x["no_load_speed"],
                "peak_power": robot.peak_power}

    def predict(self, robots: list[dict]) -> np.ndarray:
        return np.array([self.predict_one(x)["height"] for x in robots])

    def fit(self, robots: list[dict], heights: np.ndarray, leg_masses: np.ndarray) -> "PhysicsModel":
        scales = np.array([x["size_scale"] for x in robots])
        self.mu = float(np.sum(leg_masses * scales) / np.sum(scales ** 2))   # least squares through 0

        def residuals(p):
            self.c_box, self.c_crank, self.eta = p
            return np.log(self.predict(robots)) - np.log(heights)

        start = [self.c_box, self.c_crank, self.eta]
        least_squares(residuals, start, bounds=([0.01, 0.1, 0.3], [1.0, 10.0, 1.2]))
        return self

    def to_dict(self) -> dict:
        return {"kind": "physics", "mu": self.mu, "c_box": self.c_box, "c_crank": self.c_crank,
                "eta": self.eta}


# ---- 0. baselines without the data -----------------------------------------------
class PowerLimitModel:
    """Theory alone, no data, no constants: the point-mass power limit
    P / (m g) squared over 2 g, for the trunk mass (section 2 of docs/TECHNICAL_REPORT.md)."""
    name = "theory only: power limit (no data)"

    def fit(self, *_):
        return self

    def predict(self, robots: list[dict]) -> np.ndarray:
        return np.array([PointMassRobot(x["trunk_mass"], x["stall_torque"], x["no_load_speed"],
                                        GRAVITY).power_limited_height for x in robots])

    def to_dict(self) -> dict:
        return {"kind": "power_limit"}


def one_robot_model(summary_file: Path) -> PhysicsModel:
    """The physics-based model calibrated on the one robot of the study
    instead of on the data: leg mass, stroke and share of the benchmark of
    the study's optimized four-bar (1 kg, 2 N m, 20 rad/s, size 1). With one
    robot the crank-travel limit cannot be identified and is left out."""
    summary = json.loads(Path(summary_file).read_text(encoding="utf-8"))
    record = next(r for r in summary["records"] if r["name"] == "fourbar")
    m = record["metrics"]
    model = PhysicsModel(mu=m["total_mass"] - summary["config"]["parameters"].get("trunk_mass", 1.0),
                         c_box=m["stance_rise"], c_crank=1e6, eta=m["fraction_of_ideal"])
    model.name = "physics, calibrated on the study's one robot"
    return model


# ---- 2. data-driven regressions -------------------------------------------------
@dataclass
class LogPolynomialModel:
    degree: int = 1
    coefficients: np.ndarray | None = None

    @property
    def name(self) -> str:
        n = len(self.features({k: 1.0 for k in INPUTS}))
        return f"{'power law' if self.degree == 1 else 'quadratic in log inputs'} ({n} coefficients)"

    def features(self, x: dict) -> np.ndarray:
        z = [np.log(x[k]) for k in INPUTS]
        terms = [1.0, *z]
        if self.degree >= 2:
            terms += [a * b for a, b in itertools.combinations_with_replacement(z, 2)]
        return np.array(terms)

    def fit(self, robots: list[dict], heights: np.ndarray) -> "LogPolynomialModel":
        A = np.array([self.features(x) for x in robots])
        self.coefficients = np.linalg.lstsq(A, np.log(heights), rcond=None)[0]
        return self

    def predict(self, robots: list[dict]) -> np.ndarray:
        A = np.array([self.features(x) for x in robots])
        return np.exp(A @ self.coefficients)

    def to_dict(self) -> dict:
        return {"kind": "log_polynomial", "degree": self.degree,
                "coefficients": [float(c) for c in self.coefficients]}


@dataclass
class NeuralNetworkModel:
    """Multilayer perceptron on standardized log inputs, predicting log h.
    The architecture is picked by k-fold cross-validation on the training
    robots; the final model is the average of `ensemble` networks trained
    from different random starts (a single small network on 24 points
    depends noticeably on its start)."""
    candidates: tuple = (((8,), 1e-3), ((8,), 1e-2), ((16, 16), 1e-3), ((16, 16), 1e-2), ((16, 16), 1e-1))
    folds: int = 6
    ensemble: int = 5
    chosen: tuple | None = None
    cv_errors: dict | None = None

    @property
    def name(self) -> str:
        return "neural network" + (f" ({'x'.join(map(str, self.chosen[0]))} tanh, ensemble of {self.ensemble})"
                                   if self.chosen else "")

    @staticmethod
    def inputs(robots: list[dict]) -> np.ndarray:
        return np.log([[x[k] for k in INPUTS] for x in robots])

    def _train(self, z: np.ndarray, y: np.ndarray, hidden, alpha):
        from sklearn.neural_network import MLPRegressor
        from sklearn.preprocessing import StandardScaler

        scaler = StandardScaler().fit(z)
        nets = [MLPRegressor(hidden, activation="tanh", solver="lbfgs", alpha=alpha, max_iter=20000,
                             random_state=seed).fit(scaler.transform(z), y) for seed in range(self.ensemble)]
        return scaler, nets

    @staticmethod
    def _predict(model, z: np.ndarray) -> np.ndarray:
        scaler, nets = model
        return np.mean([net.predict(scaler.transform(z)) for net in nets], axis=0)

    def fit(self, robots: list[dict], heights: np.ndarray) -> "NeuralNetworkModel":
        z, y = self.inputs(robots), np.log(heights)
        order = np.random.default_rng(0).permutation(len(y))
        groups = np.array_split(order, self.folds)
        self.cv_errors = {}
        for hidden, alpha in self.candidates:
            squared = []
            for held_out in groups:
                keep = np.setdiff1d(order, held_out)
                model = self._train(z[keep], y[keep], hidden, alpha)
                squared += list((self._predict(model, z[held_out]) - y[held_out]) ** 2)
            self.cv_errors[f"{hidden} alpha={alpha:g}"] = float(np.sqrt(np.mean(squared)))
        best = min(range(len(self.candidates)),
                   key=lambda i: list(self.cv_errors.values())[i])
        self.chosen = self.candidates[best]
        self.model = self._train(z, y, *self.chosen)
        return self

    def predict(self, robots: list[dict]) -> np.ndarray:
        return np.exp(self._predict(self.model, self.inputs(robots)))

    def to_dict(self) -> dict:
        return {"kind": "neural_network", "hidden_layers": list(self.chosen[0]), "alpha": self.chosen[1],
                "ensemble": self.ensemble, "cross_validation_rms_log_error": self.cv_errors}


# ---- validation -----------------------------------------------------------------
def errors(predicted: np.ndarray, actual: np.ndarray) -> dict:
    relative = (predicted - actual) / actual
    return {"mean_abs": float(np.mean(np.abs(relative))), "max_abs": float(np.max(np.abs(relative))),
            "rms": float(np.sqrt(np.mean(relative ** 2))), "relative": [float(r) for r in relative]}


def split(runs: list[dict]) -> dict[str, list[dict]]:
    """Best run of every robot, by set; robots without a feasible design are
    left out of the regression (and reported)."""
    sets: dict[str, list[dict]] = {}
    for run in best_runs(runs):
        sets.setdefault(run["set"], []).append(run)
    return sets


def fit_and_validate(runs: list[dict]) -> dict:
    sets = split(runs)
    train = [r for r in sets.get("train", []) if r["feasible"]]
    robots = [r["robot"] for r in train]
    heights = np.array([r["height"] for r in train])
    leg_masses = np.array([r["total_mass"] - r["robot"]["trunk_mass"] for r in train])

    models, fit_times = [], {}
    for model, args in ((PhysicsModel(), (robots, heights, leg_masses)),
                        (LogPolynomialModel(1), (robots, heights)),
                        (LogPolynomialModel(2), (robots, heights)),
                        (NeuralNetworkModel(), (robots, heights))):
        start = time.perf_counter()
        model.fit(*args)
        fit_times[model.name] = time.perf_counter() - start
        models.append(model)

    for model in (PowerLimitModel(), one_robot_model(ROOT / "results" / "summary.json")):
        fit_times[model.name] = 0.0
        models.append(model)

    report = {"n_train": len(train), "infeasible": {}, "models": []}
    for set_name, set_runs in sets.items():
        bad = [r["robot"] for r in set_runs if not r["feasible"]]
        if bad:
            report["infeasible"][set_name] = bad
    for model in models:
        entry = {"name": model.name, "parameters": model.to_dict(), "fit_time": fit_times[model.name]}
        for set_name in ("train", "test", "extrapolation"):
            good = [r for r in sets.get(set_name, []) if r["feasible"]]
            if not good:
                continue
            xs = [r["robot"] for r in good]
            start = time.perf_counter()
            predicted = model.predict(xs)
            entry[f"predict_time_{set_name}"] = (time.perf_counter() - start) / len(xs)
            entry[set_name] = {**errors(predicted, np.array([r["height"] for r in good])),
                               "predicted": [float(p) for p in predicted]}
        report["models"].append(entry)

    physics = models[0]
    physics.validation = {s: {"mean_abs": report["models"][0][s]["mean_abs"],
                              "max_abs": report["models"][0][s]["max_abs"]}
                          for s in ("test", "extrapolation") if s in report["models"][0]}
    report["physics_stroke"] = {
        set_name: errors(np.array([physics.stroke(r["robot"]) for r in set_runs if r["feasible"]]),
                         np.array([r["stance_rise"] for r in set_runs if r["feasible"]]))
        for set_name, set_runs in sets.items() if set_name != "repeat" and any(r["feasible"] for r in set_runs)}
    repeat = [r for r in runs if r["set"] == "repeat" and r["feasible"]]
    if repeat:
        report["repeat_heights"] = [r["height"] for r in repeat]
    report["optimization_time"] = {"mean": float(np.mean([r["elapsed"] for r in runs])),
                                   "total": float(np.sum([r["elapsed"] for r in runs])),
                                   "runs": len(runs)}
    report["seeds"] = seed_reliability(runs, physics)
    return report, models


def seed_reliability(runs: list[dict], physics: PhysicsModel) -> dict:
    """How reliable one optimization run is: for every robot with several
    seeds, how far each run is below the best run of that robot; and whether
    the physics model recognises the runs that stopped in a local optimum
    (more than 3 % below the best of their robot) by their distance below
    the prediction (threshold: the model's largest error on the test robots)."""
    by_robot: dict[tuple, list[dict]] = {}
    for run in runs:
        if run["set"] != "repeat":
            by_robot.setdefault((run["set"], run["index"]), []).append(run)
    height = lambda r: r["height"] if r["feasible"] else 0.0
    shortfalls = []
    for robot_runs in by_robot.values():
        best = max(height(r) for r in robot_runs)
        shortfalls += [(r, 1.0 - height(r) / best) for r in robot_runs]
    gaps = np.array([max(s for r2, s in shortfalls if (r2["set"], r2["index"]) == key)
                     for key in by_robot])
    stuck = np.array([s > 0.03 for _, s in shortfalls])
    threshold = 1.0 - (physics.validation or {}).get("test", {}).get("max_abs", 0.04)
    flagged = np.array([height(r) < threshold * physics.predict_one(r["robot"])["height"] for r, _ in shortfalls])
    return {"robots": len(by_robot), "runs": len(shortfalls),
            "robots_seeds_within_1pct": int(np.sum(gaps < 0.01)),
            "robots_seeds_within_3pct": int(np.sum(gaps < 0.03)),
            "robots_seeds_apart_over_10pct": int(np.sum(gaps > 0.10)),
            "largest_gap": float(gaps.max()),
            "stuck_runs": int(stuck.sum()), "threshold": threshold,
            "stuck_runs_flagged": int(np.sum(stuck & flagged)),
            "good_runs_flagged": int(np.sum(~stuck & flagged))}


def load_physics_model(path: Path = MODEL_FILE) -> PhysicsModel:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    p = data["physics"] if "physics" in data else data
    return PhysicsModel(mu=p["mu"], c_box=p["c_box"], c_crank=p["c_crank"], eta=p["eta"],
                        validation=data.get("validation"))


# Order of the rows in the tables: baselines without the data first.
TABLE_ORDER = (4, 5, 0, 1, 2, 3)


def markdown(report: dict, runs: list[dict]) -> str:
    sets = split(runs)
    seeds, time_ = report["seeds"], report["optimization_time"]
    lines = ["# Surrogate models of the optimized four-bar", "",
             f"Training robots: {report['n_train']}. Error = relative error of the predicted jump height "
             "against the best optimized four-bar of each robot.", "",
             "## Accuracy on robots the models have not seen", "",
             "| Model | Train: mean / max | Test (inside the ranges): mean / max | "
             "Extrapolation: mean / max | Fit time | Prediction time |",
             "|---|---|---|---|---|---|"]
    for i in TABLE_ORDER:
        m = report["models"][i]
        cell = lambda s: (f"{100 * m[s]['mean_abs']:.1f} % / {100 * m[s]['max_abs']:.1f} %" if s in m else "n/a")
        lines.append(f"| {m['name']} | {cell('train')} | {cell('test')} | {cell('extrapolation')} | "
                     f"{1000 * m['fit_time']:.0f} ms | {1000 * m.get('predict_time_test', 0):.2f} ms |")
    p = report["models"][0]["parameters"]
    lines += ["", "Physics-based model constants (fitted to the training robots): "
              f"mu = {p['mu']:.4f} kg, c_box = {1000 * p['c_box']:.0f} mm, "
              f"c_crank = {p['c_crank']:.2f} rad, eta = {p['eta']:.3f}.", "",
              "| Set | Stroke predicted by the physics model: mean / max error |", "|---|---|"]
    lines += [f"| {k} | {100 * v['mean_abs']:.1f} % / {100 * v['max_abs']:.1f} % |"
              for k, v in report["physics_stroke"].items()]
    lines += ["", "## Cost and reliability of the reference data", "",
              f"{time_['runs']} optimizations, {time_['mean']:.0f} s each on one process (16 at a time), "
              f"{time_['total'] / 3600:.1f} hours of process time in all.", "",
              f"Seeds: {seeds['robots']} robots with two or more seeds. The seeds agree within 1 % for "
              f"{seeds['robots_seeds_within_1pct']}, within 3 % for {seeds['robots_seeds_within_3pct']}; "
              f"for {seeds['robots_seeds_apart_over_10pct']} they are more than 10 % apart "
              f"(largest {100 * seeds['largest_gap']:.0f} %). {seeds['stuck_runs']} of {seeds['runs']} runs "
              "ended more than 3 % below the best run of their robot (stopped in a local optimum).", "",
              f"Detection by the physics model (run below {100 * seeds['threshold']:.1f} % of the prediction): "
              f"{seeds['stuck_runs_flagged']} of the {seeds['stuck_runs']} stuck runs flagged, "
              f"{seeds['good_runs_flagged']} good runs flagged by mistake.", ""]
    if report.get("repeat_heights"):
        h = 1000 * np.array(report["repeat_heights"])
        lines += [f"The baseline robot (the study's) optimized three times, one seed each: "
                  f"{', '.join(f'{v:.2f}' for v in h)} mm (study, five seeds of the full optimizer: 43.90 mm).",
                  ""]
    names = [report["models"][i]["name"].split(" (")[0] for i in TABLE_ORDER]
    lines += ["## Every robot", "",
              "| Set | Stall torque [N m] | No-load speed [rad/s] | Trunk mass [kg] | Size | Seeds | "
              "Optimized jump [mm] | " + " | ".join(f"{n} [mm]" for n in names) + " |",
              "|" + "---|" * (7 + len(names))]
    n_seeds = {}
    for run in runs:
        n_seeds[(run["set"], run["index"])] = n_seeds.get((run["set"], run["index"]), 0) + 1
    for set_name in ("train", "test", "extrapolation"):
        good = [r for r in sets.get(set_name, []) if r["feasible"]]
        preds = [report["models"][i].get(set_name, {}).get("predicted", [None] * len(good)) for i in TABLE_ORDER]
        for k, r in enumerate(good):
            x = r["robot"]
            lines.append(f"| {set_name} | {x['stall_torque']:.2f} | {x['no_load_speed']:.1f} | "
                         f"{x['trunk_mass']:.2f} | {x['size_scale']:.2f} | {n_seeds[(set_name, r['index'])]} | "
                         f"{1000 * r['height']:.1f} | " + " | ".join(f"{1000 * p[k]:.1f}" for p in preds) + " |")
        for r in sets.get(set_name, []):
            if not r["feasible"]:
                x = r["robot"]
                lines.append(f"| {set_name} | {x['stall_torque']:.2f} | {x['no_load_speed']:.1f} | "
                             f"{x['trunk_mass']:.2f} | {x['size_scale']:.2f} | | no feasible design |"
                             + " |" * len(names))
    return "\n".join(lines) + "\n"


def figure(report: dict, runs: list[dict], models, path: Path) -> None:
    """(a) physics-based model against the optimized four-bars; (b) error of
    every model on unseen robots; (c) reliability of single optimization runs
    and their detection by the model; (d) design chart from the model."""
    import matplotlib.pyplot as plt
    from matplotlib.ticker import FixedLocator, NullLocator, ScalarFormatter

    from .plots import INK, MUTED, PALETTE

    sets = split(runs)
    fig, axes = plt.subplots(2, 2, figsize=(11, 9.5))
    (ax_a, ax_b), (ax_c, ax_d) = axes

    # (a) physics-based model
    entry, top = report["models"][0], 0.0
    for (set_name, marker, label), color in zip(
            (("train", "o", "training robots"), ("test", "s", "test robots (unseen)"),
             ("extrapolation", "^", "one input outside the ranges (unseen)")), PALETTE):
        good = [r for r in sets.get(set_name, []) if r["feasible"]]
        actual = 1000 * np.array([r["height"] for r in good])
        predicted = 1000 * np.array(entry[set_name]["predicted"])
        ax_a.plot(actual, predicted, marker, color=color, ms=6, ls="none",
                  label=f"{label}: {100 * entry[set_name]['mean_abs']:.1f} % mean, "
                        f"{100 * entry[set_name]['max_abs']:.1f} % max")
        top = max(top, actual.max(), predicted.max())
    ax_a.plot([0, top * 1.05], [0, top * 1.05], ":", color=MUTED)
    ax_a.set_xlim(0, top * 1.05)
    ax_a.set_ylim(0, top * 1.05)
    ax_a.set_xlabel("jump of the optimized four-bar [mm]")
    ax_a.set_ylabel("predicted jump [mm]")
    ax_a.set_title("(a) Physics-based model (3 constants)")
    ax_a.legend(fontsize=7, loc="upper left")

    # (b) every model, unseen robots
    order = TABLE_ORDER
    labels = ["power limit\n(theory,\nno data)", "physics,\n1 robot", "physics,\n24 robots",
              "power\nlaw", "quadratic", "neural\nnetwork"]
    x = np.arange(len(order))
    for k, (key, label, color) in enumerate((("test", "test: mean", PALETTE[1]), ("test", "test: max", PALETTE[1]),
                                             ("extrapolation", "outside: max", PALETTE[2]))):
        stat = "mean_abs" if label.endswith("mean") else "max_abs"
        values = [100 * report["models"][i][key][stat] for i in order]
        ax_b.bar(x + (k - 1) * 0.27, values, 0.25, color=color, alpha=0.45 if stat == "mean_abs" else 1.0,
                 label=label)
    ax_b.set_yscale("log")
    ax_b.yaxis.set_major_formatter(ScalarFormatter())
    ax_b.set_xticks(x)
    ax_b.set_xticklabels(labels, fontsize=7)
    ax_b.set_ylabel("error of the predicted jump [%]")
    ax_b.set_title("(b) Error on robots not used for fitting")
    ax_b.legend(fontsize=7, loc="upper right")

    # (c) single runs against the best of their robot
    physics = models[0]
    best: dict[tuple, float] = {}
    for run in runs:
        if run["set"] != "repeat":
            key = (run["set"], run["index"])
            best[key] = max(best.get(key, 0.0), run["height"] if run["feasible"] else 0.0)
    seeds = report["seeds"]
    for run in runs:
        if run["set"] == "repeat" or not run["feasible"]:
            continue
        b = best[(run["set"], run["index"])]
        ratio = run["height"] / physics.predict_one(run["robot"])["height"]
        stuck = run["height"] < 0.97 * b
        ax_c.plot(1000 * b, 100 * run["height"] / b, "o" if not stuck else "X", ms=5 if not stuck else 7,
                  color=(PALETTE[3] if ratio < seeds["threshold"] else PALETTE[0]) if stuck else MUTED,
                  alpha=0.9 if stuck else 0.5)
    ax_c.plot([], [], "o", color=MUTED, label="run within 3 % of the best seed")
    ax_c.plot([], [], "X", color=PALETTE[3], label=f"stuck run flagged by the model "
                                                   f"({seeds['stuck_runs_flagged']} of {seeds['stuck_runs']})")
    ax_c.plot([], [], "X", color=PALETTE[0], label="stuck run not flagged")
    ax_c.axhline(97, color=MUTED, ls=":", lw=1)
    ax_c.set_xscale("log")
    ax_c.xaxis.set_major_formatter(ScalarFormatter())
    ax_c.set_xlabel("best jump of the robot [mm]")
    ax_c.set_ylabel("jump of one run / best run of the robot [%]")
    ax_c.set_title(f"(c) One optimization run is not reliable ({seeds['runs']} runs)")
    ax_c.legend(fontsize=7, loc="lower left")

    # (d) design chart from the physics-based model
    torques = np.geomspace(*INPUT_RANGES["stall_torque"], 40)
    speeds = np.geomspace(*INPUT_RANGES["no_load_speed"], 40)
    grid = np.array([[physics.predict_one({**BASELINE, "stall_torque": t, "no_load_speed": w})["height"]
                      for t in torques] for w in speeds])
    contour = ax_d.contourf(torques, speeds, 1000 * grid, levels=12, cmap="Blues")
    lines = ax_d.contour(torques, speeds, 1000 * grid, levels=[25, 50, 100, 150], colors=INK, linewidths=0.8)
    ax_d.clabel(lines, fmt="%d mm", fontsize=7)
    fig.colorbar(contour, ax=ax_d, label="predicted jump [mm]")
    for power in (10, 20, 40):
        ax_d.plot(torques, 4 * power / torques, "--", color=MUTED, lw=1)
        t_label = 4 * power / 36.0
        if INPUT_RANGES["stall_torque"][0] <= t_label <= INPUT_RANGES["stall_torque"][1]:
            ax_d.text(t_label, 36.0, f"{power} W", fontsize=7, color=INK, ha="center")
    ax_d.plot(BASELINE["stall_torque"], BASELINE["no_load_speed"], "o", color=PALETTE[1], ms=8,
              label="motor of the study")
    ax_d.set_xscale("log")
    ax_d.set_yscale("log")
    for axis, ticks in ((ax_d.xaxis, [1, 1.5, 2, 3, 4]), (ax_d.yaxis, [10, 15, 20, 30, 40])):
        axis.set_major_locator(FixedLocator(ticks))
        axis.set_minor_locator(NullLocator())
        axis.set_major_formatter(ScalarFormatter())
    ax_d.set_xlim(*INPUT_RANGES["stall_torque"])
    ax_d.set_ylim(*INPUT_RANGES["no_load_speed"])
    ax_d.set_xlabel("motor stall torque [N m]")
    ax_d.set_ylabel("motor no-load speed [rad/s]")
    ax_d.set_title("(d) Design chart: 1 kg body, 150 x 300 mm box\n(dashed: same peak power)")
    ax_d.legend(fontsize=7, loc="lower left")
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--data", default=str(DATA_FILE))
    parser.add_argument("--output", default=str(MODEL_FILE.parent))
    args = parser.parse_args(argv)
    runs = load_runs(Path(args.data))
    report, models = fit_and_validate(runs)
    out = Path(args.output)
    out.mkdir(parents=True, exist_ok=True)
    physics = report["models"][0]
    validation = {s: {"mean_abs": physics[s]["mean_abs"], "max_abs": physics[s]["max_abs"]}
                  for s in ("test", "extrapolation") if s in physics}
    (out / "model.json").write_text(json.dumps({"physics": models[0].to_dict(), "input_ranges": INPUT_RANGES,
                                                "validation": validation}, indent=2), encoding="utf-8")
    (out / "validation.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    (out / "validation.md").write_text(markdown(report, runs), encoding="utf-8")
    figures = ROOT / "results" / "figures"
    figures.mkdir(parents=True, exist_ok=True)
    figure(report, runs, models, figures / "surrogate.png")
    print(markdown(report, runs))


if __name__ == "__main__":
    main()
