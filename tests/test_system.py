"""System tests: the whole program, from a configuration file to result files.

Each test names the requirement (F = functional, P = performance, as listed
in docs/TECHNICAL_REPORT.md) that it demonstrates.
"""

import copy
import json

import pytest

from linkjump.study import evaluate_record, load_config, load_summary, main, run_study

pytestmark = pytest.mark.slow


@pytest.fixture(scope="module")
def quick_run(tmp_path_factory):
    """Run the complete pipeline once on the small configuration."""
    output = tmp_path_factory.mktemp("results")
    main(["--config", "configs/quick.json", "--output", str(output), "--workers", "4"])
    return output, load_summary(output)


def test_F1_F5_pipeline_writes_all_result_files(quick_run):
    output, summary = quick_run
    for name in ("summary.json", "summary.md", "jump.gif", "designs/single_link.json",
                 "figures/designs.png", "figures/comparison.png", "figures/motor.png",
                 "figures/forces.png", "figures/convergence.png", "figures/theory.png",
                 "figures/leverage.png"):
        assert (output / name).stat().st_size > 0, name
    assert [r["name"] for r in summary["records"]] == [
        "single_link", "single_link_initial", "single_link_spring", "single_link_x1.5",
        "single_link_travel"]
    markdown = (output / "summary.md").read_text(encoding="utf-8")
    for heading in ("## 4. Size of the leg", "## 5. Design limits", "## 6. Motor model",
                    "## 7. Manufacturing errors", "## 8. Verification"):
        assert heading in markdown, heading
    records = {record["name"]: record for record in summary["records"]}
    assert records["single_link"]["robustness"]["samples"] == 8
    assert "robustness" not in records["single_link_spring"]


def test_case_overrides_reach_the_saved_design_and_its_re_simulation(quick_run):
    """A case's own limits and parameters are stored with its design, so the
    design file alone reproduces it (here: a braking motor, a longer travel)."""
    _, summary = quick_run
    record = {r["name"]: r for r in summary["records"]}["single_link_travel"]
    assert record["limits"] == {"min_crank_travel": 0.5}
    evaluation = evaluate_record(summary["config"], record)
    assert evaluation.leg.params.motor_brakes
    assert abs(evaluation.leg.crank_end - evaluation.leg.crank_start) >= 0.5
    assert evaluation.jump.height == pytest.approx(record["metrics"]["height"], rel=1e-9)


def test_F3_optimized_designs_are_feasible_and_improve_on_the_first_feasible_one(quick_run):
    _, summary = quick_run
    records = {record["name"]: record for record in summary["records"]}
    assert all(record["feasible"] for record in records.values())
    assert records["single_link"]["metrics"]["height"] >= records["single_link_initial"]["metrics"]["height"]
    assert records["single_link"]["metrics"]["height"] > 0.01


def test_P2_energy_balance_of_every_reported_design(quick_run):
    _, summary = quick_run
    for record in summary["records"]:
        metrics = record["metrics"]
        assert metrics["energy_error"] / metrics["motor_work"] < 1e-4, record["name"]


def test_P4_saved_design_reproduces_its_reported_height(quick_run):
    """A design file plus the configuration must be enough to get the same
    number again, also with a different integrator tolerance."""
    output, summary = quick_run
    with open(output / "designs" / "single_link.json", encoding="utf-8") as file:
        record = json.load(file)
    reported = record["metrics"]["height"]
    assert evaluate_record(summary["config"], record).jump.height == pytest.approx(reported, rel=1e-9)
    assert evaluate_record(summary["config"], record, rtol=1e-7).jump.height == pytest.approx(reported, rel=1e-3)
    assert record["tolerance_check"] < 1e-3


def test_P3_same_configuration_gives_the_same_result_again(quick_run, tmp_path):
    _, summary = quick_run
    config = copy.deepcopy(summary["config"])
    config["cases"] = config["cases"][:1]
    again = run_study(config, tmp_path, workers=2, log=lambda message: None)
    first = summary["records"][0]
    assert again["records"][0]["values"] == pytest.approx(first["values"])
    assert again["records"][0]["metrics"]["height"] == pytest.approx(first["metrics"]["height"], rel=1e-9)


def test_F2_impossible_limits_end_with_a_reason_not_a_crash(tmp_path):
    config = load_config("configs/quick.json")
    config["limits"]["min_stroke"] = 5.0          # no 0.25 m link can extend by 5 m
    config["cases"] = config["cases"][:1]
    config["optimizer"].update(max_generations=3, seeds=[0])
    messages = []
    summary = run_study(config, tmp_path, workers=2, log=messages.append)
    record = summary["records"][0]
    assert not record["feasible"]
    assert "C5a_stroke" in record["reasons"]
    assert any("no feasible design found" in message for message in messages)
    assert "no feasible design" in (tmp_path / "summary.md").read_text(encoding="utf-8")
