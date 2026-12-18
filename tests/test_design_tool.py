"""The design tool (linkjump/design.py) and its window (linkjump/app.py).
The optimization runs with a tiny population, so the leg is not a good one;
the tests check the plumbing: inputs reach the problem, the result is
reported, saved and can be rebuilt from the saved file."""

import json
import os

import numpy as np
import pytest

from linkjump.design import (Robot, design_for_target, format_value, load_catalog, main, optimize_leg, predict,
                             report, report_inverse, save, screen_motors, suspicious_run, tolerance_check)
from linkjump.surrogate import PhysicsModel

TINY = {"population": 4, "max_generations": 12, "zoom_stages": 0, "zoom_generations": 0, "tolerance": 1e-6}


def test_robot_rejects_non_positive_inputs():
    with pytest.raises(ValueError):
        Robot(trunk_mass=0.0)
    with pytest.raises(ValueError):
        Robot(stall_torque=float("nan"))
    assert Robot(size_scale=1.2).box_mm == pytest.approx((180.0, 360.0))


def test_prediction_warns_outside_the_data():
    model = PhysicsModel()
    assert predict(Robot(), model)["outside_data"] == []
    assert predict(Robot(trunk_mass=3.0, no_load_speed=70.0), model)["outside_data"] == \
        ["no_load_speed", "trunk_mass"]


def test_prediction_never_exceeds_the_power_limit():
    model = PhysicsModel(eta=1.0)
    for robot in (Robot(), Robot(4.0, 10.0, 0.5, 1.4), Robot(1.0, 40.0, 2.0, 0.6)):
        p = predict(robot, model)
        assert 0.0 < p["height"] <= p["power_limited_height"]


def test_format_value_units():
    assert format_value("crank_length", 0.0743).strip() == "74.3 mm"
    assert format_value("crank_travel", -np.pi / 2).strip() == "-90.0 deg"
    assert format_value("branch", 1.0).strip() == "1"


@pytest.fixture(scope="module")
def tiny_result():
    robot = Robot(stall_torque=2.5, no_load_speed=18.0, trunk_mass=1.2, size_scale=1.1)
    generations = []
    result = optimize_leg(robot, workers=1, optimizer=TINY, max_seeds=1,
                          progress=lambda g, n, best: generations.append((g, n)))
    return robot, result, generations


def test_inputs_reach_the_optimized_problem(tiny_result):
    robot, result, generations = tiny_result
    record = result["record"]
    assert record["parameters"] == {"stall_torque": 2.5, "no_load_speed": 18.0, "trunk_mass": 1.2}
    assert record["size_scale"] == 1.1
    leg = result["evaluation"].leg
    assert leg.params.stall_torque == 2.5 and leg.params.trunk_mass == 1.2
    # progress reported every generation up to the planned total
    assert generations[0] == (1, TINY["max_generations"])
    assert [g for g, _ in generations] == list(range(1, len(generations) + 1))


def test_report_and_saved_design_can_be_rebuilt(tiny_result, tmp_path):
    from linkjump.study import evaluate_record

    robot, result, _ = tiny_result
    prediction = predict(robot, PhysicsModel())
    text = report(robot, prediction, result)
    assert "Prediction" in text and "Optimized four-bar" in text
    paths = save(result, prediction, tmp_path, animation=False)
    data = json.loads((tmp_path / "design.json").read_text(encoding="utf-8"))
    assert data["record"]["robot"] == robot.inputs()
    if data["record"]["feasible"]:
        assert (tmp_path / "leg.png") in paths
        again = evaluate_record(result["config"], data["record"])
        assert again.jump.height == pytest.approx(data["record"]["metrics"]["height"], rel=1e-6)


def test_command_line_prediction(capsys):
    main(["--stall-torque", "3", "--no-load-speed", "15", "--mass", "1.5", "--size", "1.2"])
    out = capsys.readouterr().out
    assert "peak power 11.2 W" in out and "jump height" in out and "WARNING" not in out
    with pytest.raises(SystemExit):
        main(["--mass", "-1"])


@pytest.mark.skipif(os.environ.get("CI") == "true",
                    reason="needs a display")
def test_window_updates_the_prediction():
    tk = pytest.importorskip("tkinter")
    from linkjump.app import DesignApp
    try:
        root = tk.Tk()
    except tk.TclError:
        pytest.skip("no display")
    try:
        root.withdraw()
        app = DesignApp(root)
        first = app.prediction["height"]
        app.motor_values["stall_torque"].set(3.0)
        app.update_prediction()
        assert app.prediction["height"] > first
        # a higher target leaves fewer motors
        passing = sum(r["passes"] for r in app.screen)
        app.target_values["target_mm"].set(200.0)
        app.update_screen()
        assert sum(r["passes"] for r in app.screen) < passing
        assert len(app.table.get_children()) == len(app.catalog)
        app.tabs.select(1)
        app.motor_values["trunk_mass"].set(2.8)       # heavier than any robot of the data
        app.update_prediction()
        assert "outside the data: trunk_mass" in app.estimate.cget("text")
        # a saved design opens without optimizing, and its jump can be played
        app.open_path(next(iter(app.gallery.values())))
        assert app.current["result"]["record"]["feasible"]
        player = app.player
        assert player.times[0] == 0.0 and player.times[-1] == pytest.approx(player.duration)
        player.scrubbed(len(player.times) - 1)          # the last frame: landed again
        assert not player.playing and player.frame == len(player.times) - 1
        apex = max(point[1] for point in player.trail)
        assert apex - player.trail[0][1] > app.current["result"]["record"]["metrics"]["height"]
    finally:
        root.destroy()


CATALOG = [{"name": "weak", "mass": 0.1, "stall_torque": 1.0, "no_load_speed": 20.0},
           {"name": "strong", "mass": 0.3, "stall_torque": 3.0, "no_load_speed": 20.0},
           {"name": "strong-light", "mass": 0.2, "stall_torque": 3.0, "no_load_speed": 20.0}]


def test_screening_keeps_motors_that_pass_with_the_largest_error_lightest_first():
    model = PhysicsModel(validation={"test": {"mean_abs": 0.02, "max_abs": 0.05}})
    rows = screen_motors(0.05, 0.8, 1.0, CATALOG, model)
    assert [r["motor"]["name"] for r in rows if r["passes"]] == ["strong-light", "strong"]
    for row in rows:
        assert row["robot"].trunk_mass == pytest.approx(0.8 + row["motor"]["mass"])
        assert row["lowest"] == pytest.approx(row["expected"] * 0.95)
        assert row["passes"] == (row["lowest"] >= 0.05)
    # margins against manufacturing errors cost height, so fewer motors pass
    strong = next(r for r in rows if r["motor"]["name"] == "strong")
    robust = screen_motors(strong["lowest"] * 0.99, 0.8, 1.0, CATALOG, model, robust=True)
    assert not next(r for r in robust if r["motor"]["name"] == "strong")["passes"]


def test_catalog_file_is_consistent():
    catalog = load_catalog()
    assert len({m["name"] for m in catalog}) == len(catalog)
    for motor in catalog:
        assert motor["stall_torque"] * motor["no_load_speed"] / 4 == pytest.approx(motor["peak_power"], rel=1e-3)
    assert any(m["stall_torque"] == 2.0 and m["no_load_speed"] == 20.0 for m in catalog)   # the study's motor


def test_suspicious_run_uses_the_largest_error():
    prediction = {"height": 0.1, "expected_error": {"mean_abs": 0.02, "max_abs": 0.04}}
    assert not suspicious_run(0.097, prediction)
    assert suspicious_run(0.095, prediction)


def test_no_motor_reaches_an_impossible_target():
    outcome = design_for_target(5.0, 1.0, 1.0, CATALOG, log=lambda _: None)
    assert outcome["result"] is None and outcome["tried"] == []
    assert "no motor of the catalog reaches the target" in report_inverse(outcome)


def fake_design_steps(monkeypatch, heights: dict, buildable: dict) -> list:
    """Replace the optimization and the tolerance check by stand-ins: the
    height of a leg and whether it is buildable depend only on (motor, margins)."""
    import linkjump.design as design

    calls = []

    def optimize(robot, robust=False, **_):
        name = next(m["name"] for m in CATALOG if m["stall_torque"] == robot.stall_torque
                    and m["mass"] == pytest.approx(robot.trunk_mass - 0.8))
        calls.append((name, robust))
        record = {"feasible": True, "metrics": {"height": heights[name, robust]}, "elapsed": 1.0, "runs": [],
                  "values": {}}
        return {"record": record, "key": (name, robust)}

    def check(result, *_):
        return {"passes": buildable[result["key"]]}
    monkeypatch.setattr(design, "optimize_leg", optimize)
    monkeypatch.setattr(design, "tolerance_check", check)
    monkeypatch.setattr(design, "load_physics_model",
                        lambda _path: PhysicsModel(validation={"test": {"mean_abs": 0.02, "max_abs": 0.05}}))
    return calls


def test_a_leg_that_breaks_a_rule_within_the_tolerances_is_designed_again(monkeypatch):
    # without margins the leg reaches the target but is not buildable:
    # the same motor is designed again with margins, and that one is kept
    calls = fake_design_steps(monkeypatch, {("strong-light", False): 0.06, ("strong-light", True): 0.055},
                              {("strong-light", False): False, ("strong-light", True): True})
    outcome = design_for_target(0.05, 0.8, 1.0, CATALOG, robust=False, log=lambda _: None)
    assert calls == [("strong-light", False), ("strong-light", True)]
    assert outcome["result"]["key"] == ("strong-light", True)
    assert [t["buildable"] for t in outcome["tried"]] == [False, True]


def test_the_next_motor_is_tried_when_the_leg_with_margins_is_not_buildable(monkeypatch):
    calls = fake_design_steps(monkeypatch, {("strong-light", True): 0.06, ("strong", True): 0.06},
                              {("strong-light", True): False, ("strong", True): True})
    outcome = design_for_target(0.04, 0.8, 1.0, CATALOG, robust=True, log=lambda _: None)
    assert calls == [("strong-light", True), ("strong", True)]
    assert outcome["motor"]["name"] == "strong"
    # nothing buildable: the first leg that reached the target, marked as such
    calls = fake_design_steps(monkeypatch, {("strong-light", True): 0.06, ("strong", True): 0.06},
                              {("strong-light", True): False, ("strong", True): False})
    outcome = design_for_target(0.04, 0.8, 1.0, CATALOG, robust=True, log=lambda _: None)
    assert outcome["motor"]["name"] == "strong-light" and not outcome["result"]["tolerance"]["passes"]
    assert len(outcome["tried"]) == 2


def test_tolerance_check_of_the_study_design():
    """The study's robust four-bar met every rule at all 512 corners
    (docs/TECHNICAL_REPORT.md 6.7); the check of the design tool must find the same."""
    from linkjump.study import evaluate_record, load_config

    config = load_config("configs/default.json")
    record = json.loads(open("results/designs/fourbar_robust.json", encoding="utf-8").read())
    record = record.get("record", record)
    result = {"config": config, "record": record, "evaluation": evaluate_record(config, record)}
    check = tolerance_check(result, samples=5)
    assert check["corners"] == 512 and check["corners_breaking_a_limit"] == 0 and check["passes"]
