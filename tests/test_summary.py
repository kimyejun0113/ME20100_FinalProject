"""Which saved records the summary tables put side by side (linkjump/summary.py).

No simulation: the records are stubs with only the fields the selectors read.
"""

from linkjump.summary import limit_sweep_records, main_records, reference_record, size_sweep_records


def _record(name, group="main", size=1.0, limits=None, spring=False, objective="jump", seeds=True):
    record = {"name": name, "topology": "fourbar", "objective": objective, "group": group,
              "size_scale": size, "spring": spring, "feasible": True}
    if limits:
        record["limits"] = limits
    if seeds:
        record["seeds"] = []
    return record


SUMMARY = {"records": [
    _record("fourbar"),
    _record("fourbar_force", objective="force"),
    _record("fourbar_spring", spring=True),
    _record("fourbar_first_feasible", seeds=False),     # derived record, not optimized itself
    _record("fourbar_robust", limits={"transmission_min_deg": 42.0}),
    _record("fourbar_size_0p5", group="size_sweep", size=0.5),
    _record("fourbar_size_1p5", group="size_sweep", size=1.5),
    _record("fourbar_transmission_40", group="limit_sweep", limits={"transmission_min_deg": 40.0}),
]}


def test_groups_are_separated():
    assert [r["name"] for r in main_records(SUMMARY)] == [
        "fourbar", "fourbar_force", "fourbar_spring", "fourbar_first_feasible", "fourbar_robust"]
    assert [r["name"] for r in limit_sweep_records(SUMMARY)] == ["fourbar_transmission_40"]


def test_a_main_case_with_its_own_limits_is_not_the_reference_of_a_sweep():
    # Regression: the robust case (stricter limits, size 1) used to appear as a
    # second "size 1.00" row of the size table.
    sweep = limit_sweep_records(SUMMARY)[0]
    assert reference_record(SUMMARY, sweep)["name"] == "fourbar"
    assert [r["name"] for r in size_sweep_records(SUMMARY)] == [
        "fourbar_size_0p5", "fourbar", "fourbar_size_1p5"]


def test_no_reference_when_no_main_case_of_the_same_kind():
    summary = {"records": [r for r in SUMMARY["records"] if r["name"] != "fourbar"]}
    assert reference_record(summary, limit_sweep_records(summary)[0]) is None
    assert [r["name"] for r in size_sweep_records(summary)] == ["fourbar_size_0p5", "fourbar_size_1p5"]
