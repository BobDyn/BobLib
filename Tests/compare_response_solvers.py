"""Compare two fixed-grid VehicleSim benchmark runs on their shared samples."""

import argparse
import json
from pathlib import Path

import numpy as np

# Maximum absolute numerical differences in SI units for this benchmark.
LIMITS = {
    "accY": 0.02,
    "accX": 0.02,
    "velX": 0.005,
    "yawVel": 0.002,
    "roll": 0.0002,
    "sideslip": 0.0002,
    "handwheelAngle": 0.0001,
    "handwheelTorque": 0.05,
    **{f"Fz_{wheel}": 1.0 for wheel in ("FL", "FR", "RL", "RR")},
}


def trace(path: Path) -> np.ndarray:
    data = np.atleast_1d(np.genfromtxt(path, delimiter=",", names=True))
    if not {"time", *LIMITS} <= set(data.dtype.names or ()):
        raise ValueError(f"Missing comparison signals in {path}")
    if len(data) < 2 or any(not np.isfinite(data[name]).all() for name in ("time", *LIMITS)):
        raise ValueError(f"Incomplete or nonfinite trace in {path}")
    # OpenModelica can emit both sides of an event even with noEventEmit.
    # Keep the post-event sample, including at initialization.
    data = data[np.r_[np.abs(np.diff(data["time"])) > 1e-9, True]]
    if len(data) < 2 or abs(data["time"][0]) > 1e-9 or (np.diff(data["time"]) < 0).any():
        raise ValueError(f"Expected strictly increasing time starting at zero in {path}")
    return data


def compare(reference: Path, candidate: Path) -> list[dict]:
    a, b = [json.loads((root / "report.json").read_text()) for root in (reference, candidate)]
    # The nonlinear solver is the only benchmark setting that may vary.
    settings = (a.keys() | b.keys() | {"binary_sha256", "init_sha256", "tolerance"}) - {"nls", "cases"}
    for key in sorted(settings):
        if key not in a or key not in b or a[key] is None or a[key] != b[key]:
            raise ValueError(f"Missing or different benchmark setting: {key}")
    if not a["cases"] or len(a["cases"]) != len(b["cases"]):
        raise ValueError("Expected the same nonempty case list")
    rows = []
    for old, new in zip(a["cases"], b["cases"], strict=True):
        name = old["name"]
        if any(old[k] != new[k] for k in ("name", "kind", "stop", "overrides")):
            raise ValueError(f"Different maneuver inputs for {name}")
        for case in (old, new):
            if not case["solver_completed"] or not 0 < case["wall_s"] < float("inf"):
                raise ValueError(f"Incomplete benchmark for {name}")
        x, y = [trace(root / name / "result.csv") for root in (reference, candidate)]
        step = 0.0025 if old["kind"] == "ramp" else 0.001
        for case, samples in ((old, x), (new, y)):
            times = samples["time"]
            intervals = np.diff(times)
            # A state event may stop the solver between two output ticks.
            short_end = (
                case["termination_reason"] in {"linearity_limit", "settled", "tire_load_limit", "sideslip_limit"}
                and intervals[-1] < step
            )
            regular = intervals[:-1] if short_end else intervals
            if not np.isclose(times[-1], case["final"]["time"], rtol=0, atol=1e-9) or not np.allclose(
                regular, step, rtol=0, atol=1e-9
            ):
                raise ValueError(f"Unexpected output grid or truncated trace for {name}")
        n = min(len(x), len(y))
        if abs(x["time"][n-1] - y["time"][n-1]) > 1e-9:
            n -= 1
        errors = {k: float(np.max(np.abs(x[k][:n] - y[k][:n]))) for k in LIMITS}
        delta = abs(float(x["time"][-1] - y["time"][-1]))
        passed = (
            n >= 2
            and old["termination_reason"] == new["termination_reason"]
            and delta < 0.01
            and all(errors[k] <= limit for k, limit in LIMITS.items())
        )
        rows.append(
            dict(
                name=name,
                passed=passed,
                shared_samples=n,
                max_abs=errors,
                end_difference_s=delta,
                state_events=[old.get("state_events"), new.get("state_events")],
                wall_s=[old["wall_s"], new["wall_s"]],
                speedup=old["wall_s"] / new["wall_s"] if passed else None,
            )
        )
    return rows


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("candidate", type=Path)
    args = parser.parse_args()
    results = compare(args.reference, args.candidate)
    print(json.dumps({"limits": LIMITS, "cases": results}, indent=2))
    raise SystemExit(0 if all(row["passed"] for row in results) else 1)
