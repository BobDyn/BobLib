"""Protect speed comparisons against mismatched inputs and missing physics."""

import csv
import json

import pytest
from compare_response_solvers import LIMITS, compare


def run(root, signal="accY", error=0, **updates):
    folder = root / "step-15"
    folder.mkdir(parents=True)
    case = dict(
        name=folder.name,
        kind="step",
        stop=6,
        overrides={"initialVel": 15},
        termination_reason="settled",
        final={"time": 0.002},
        wall_s=2,
        solver_completed=True,
    )
    case.update(updates)
    (root / "report.json").write_text(json.dumps({"cases": [case]}))
    with (folder / "result.csv").open("w") as f:
        writer = csv.DictWriter(f, fieldnames=["time", *LIMITS])
        writer.writeheader()
        for time in (0, 0.001, 0.002):
            row = dict.fromkeys(LIMITS, 0.0)
            row[signal] = error if time == 0.001 else 0.0
            writer.writerow(dict(row, time=time))
    return root


def test_matched_timing(tmp_path):
    (row,) = compare(run(tmp_path / "a"), run(tmp_path / "b", wall_s=1))
    assert row["passed"] and row["speedup"] == 2


@pytest.mark.parametrize("signal", ["Fz_FL", "yawVel", "handwheelAngle", "handwheelTorque"])
def test_single_sample_difference_blocks_speedup(tmp_path, signal):
    (row,) = compare(run(tmp_path / "a"), run(tmp_path / "b", signal, 2 * LIMITS[signal]))
    assert not row["passed"] and row["speedup"] is None


@pytest.mark.parametrize(
    "changes",
    [
        {"overrides": {"initialVel": 20}},
        {"solver_completed": False},
        {"error": float("nan")},
        {"final": {"time": 1}},
        {"wall_s": 0},
    ],
)
def test_unmatched_or_incomplete(tmp_path, changes):
    with pytest.raises(ValueError):
        compare(run(tmp_path / "a"), run(tmp_path / "b", **changes))


def test_post_event_value_wins(tmp_path):
    reference = run(tmp_path / "a")
    candidate = run(tmp_path / "b")
    trace = candidate / "step-15/result.csv"
    lines = trace.read_text().splitlines()
    lines.insert(2, lines[2].replace(",0.0,", ",2.0,", 1))
    trace.write_text("\n".join(lines) + "\n")
    assert compare(reference, candidate)[0]["passed"]
