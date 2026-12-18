"""Protect speed comparisons against mismatched inputs and missing physics."""

import csv
import json

import pytest
from compare_response_solvers import LIMITS, compare


def run(root, signal="accY", error=0, times=(0, 0.001, 0.002), settings=None, **updates):
    folder = root / "step-15"
    folder.mkdir(parents=True)
    case = dict(
        name=folder.name,
        kind="step",
        stop=6,
        overrides={"initialVel": 15},
        termination_reason="settled",
        final={"time": times[-1]},
        wall_s=2,
        solver_completed=True,
    )
    case.update(updates)
    report = dict(binary_sha256="a" * 64, init_sha256="b" * 64, tolerance=1e-6,
                  nls="default", case_timeout_s=180, cases=[case])
    report.update(settings or {})
    (root / "report.json").write_text(json.dumps(report))
    with (folder / "result.csv").open("w") as f:
        writer = csv.DictWriter(f, fieldnames=["time", *LIMITS])
        writer.writeheader()
        for time in times:
            row = dict.fromkeys(LIMITS, 0.0)
            row[signal] = error if time == 0.001 else 0.0
            writer.writerow(dict(row, time=time))
    return root


def test_matched_timing(tmp_path):
    (row,) = compare(run(tmp_path / "a"), run(tmp_path / "b", wall_s=1, settings={"nls": "hybrid"}))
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


@pytest.mark.parametrize("key,value", [
    ("binary_sha256", "c" * 64), ("init_sha256", "d" * 64), ("tolerance", 1e-4),
    ("execution", "parallel"), ("case_timeout_s", 30),
])
def test_changed_benchmark_settings_block_speedup(tmp_path, key, value):
    with pytest.raises(ValueError, match=key):
        compare(run(tmp_path / "a"), run(tmp_path / "b", settings={key: value}))


def test_absent_hashes_are_not_a_match(tmp_path):
    for folder in (tmp_path / "a", tmp_path / "b"):
        path = run(folder) / "report.json"
        report = json.loads(path.read_text())
        del report["binary_sha256"]
        path.write_text(json.dumps(report))
    with pytest.raises(ValueError, match="binary_sha256"):
        compare(tmp_path / "a", tmp_path / "b")


def test_event_endpoints_only_compared_at_shared_times(tmp_path):
    reference = run(tmp_path / "a", kind="ramp", termination_reason="tire_load_limit",
                    times=(0, 0.0025, 0.004))
    candidate = run(tmp_path / "b", kind="ramp", termination_reason="tire_load_limit",
                    times=(0, 0.0025, 0.0041))
    row, = compare(reference, candidate)
    assert row["passed"] and row["shared_samples"] == 2
    assert row["end_difference_s"] == pytest.approx(0.0001)
    other = run(tmp_path / "c", kind="ramp", termination_reason="sideslip_limit",
                times=(0, 0.0025, 0.004))
    row, = compare(reference, other)
    assert not row["passed"] and row["speedup"] is None and row["shared_samples"] == 3


@pytest.mark.parametrize("times", [(0, 0.0009, 0.002), (0, 0.001, 0.0021)])
def test_irregular_interior_or_long_final_interval_is_rejected(tmp_path, times):
    with pytest.raises(ValueError, match="grid"):
        compare(run(tmp_path / "a"), run(tmp_path / "b", times=times))
