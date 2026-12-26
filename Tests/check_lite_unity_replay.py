"""Evaluate BobDIL delivery deadlines and telemetry against the native plugin."""

import tool_paths  # noqa: F401

# isort: split
import argparse
import json
from pathlib import Path

import numpy as np
from build_lite_direct_fmu import sha


def step_profile(path, count):
    """Decompose a late delivery into work and gaps since the last on-time tick."""
    data = np.loadtxt(path, delimiter=",", ndmin=2)
    if data.shape not in ((count, 8), (count, 9), (count, 10)) or not np.isfinite(data).all():
        raise ValueError("Missing native timing samples")
    begin, end, cpu, throttle, brake, steer, speed, torque = data.T[:8]
    due = np.arange(count) / 120
    if (
        np.any(begin < due - 1e-5)
        or np.any(begin[1:] < end[:-1])
        or np.any(end <= begin)
        or np.any(cpu < 0)
        or not np.any(cpu > 0)
    ):
        raise ValueError("Invalid step or process clock")
    wall = end - begin
    late = end - (due + 1 / 120)
    waiting = begin - np.maximum(due, np.r_[0.0, end[:-1]])
    peak = int(late.argmax())
    previous = np.flatnonzero(late[:peak] <= 0)
    first = int(previous[-1] + 1) if len(previous) else 0
    window = slice(first, peak + 1)

    def ms(a):
        return float(np.sum(a[window]) * 1000)

    budget = (peak + 1 - first) * 1000 / 120
    main = {}
    delays = {}
    if data.shape[1] >= 9:
        leader = data[:, 8]
        if np.any(leader < 0) or not np.any(leader > 0):
            raise ValueError("Invalid native thread clock")
        # The process and thread timestamps are taken sequentially. Clamp
        # only after summation to avoid biasing small differences upward.
        main = dict(
            main_cpu_s=float(sum(leader)),
            max_main_ms=float(leader.max() * 1000),
            aux_cpu_s=max(0.0, float(sum(cpu - leader))),
            max_aux_ms=max(0.0, float(max(cpu - leader) * 1000)),
        )
        delays = dict(
            main_cpu_ms=ms(leader),
            other_call_ms=ms(wall - leader),
            aux_cpu_ms=max(0.0, ms(cpu - leader)),
        )
        if data.shape[1] == 10:
            queued = data[:, 9]
            if np.any(queued < 0):
                raise ValueError("Invalid worker queue time")
            main.update(queued_s=float(sum(queued)), max_queued_ms=float(queued.max() * 1000))
            delays.update(queued_ms=ms(queued))
    return dict(
        sha256=sha(path),
        ticks=count,
        call_s=float(sum(wall)),
        process_cpu_s=float(sum(cpu)),
        **main,
        worst_call_ms=float(wall.max() * 1000),
        worst_process_ms=float(cpu.max() * 1000),
        max_lag_ms=float(max(0, late.max()) * 1000),
        misses_25ms=int(sum(late > 0.025)),
        worst_window=dict(
            first_tick=first + 1,
            last_tick=peak + 1,
            budget_ms=budget,
            process_cpu_ms=ms(cpu),
            dispatch_ms=ms(waiting),
            **delays,
            start_speed_mps=float(speed[first]),
            end_speed_mps=float(speed[peak]),
            peak_brake=float(brake[window].max()),
            peak_throttle=float(throttle[window].max()),
            peak_steering_rad=float(abs(steer[window]).max()),
            peak_torque_Nm=float(abs(torque[window]).max()),
        ),
    )


def check_frames(project, info, trace, count):
    """Evaluate state availability at the driver's display sampling instants."""
    runs = []
    for hz in (60, 120):
        path = project / f"frames{hz}.csv"
        data = np.loadtxt(path, delimiter=",")
        if data.shape[1] != 7 or not np.isfinite(data).all():
            raise ValueError("Invalid display sample")
        target, latest, prediction, speed, submitted, received, dropped = data.T
        if (
            received[-1] != count
            or submitted[-1] != count
            or np.any(received > submitted)
            or np.any(np.diff(received) < 0)
            or np.any(np.diff(target) < 0)
            or np.max(abs(latest - received / 120)) > 1e-8
        ):
            raise ValueError("Invalid submission or completion sequence")
        age = np.maximum(0, target - latest) * 1000
        if np.max(abs(prediction * 1000 - np.maximum(0, age - 1000 / 120))) > 1e-5:
            raise ValueError("Unexpected presentation delay")
        runs.append(
            dict(
                frame_rate=hz,
                frames=len(age),
                ticks=int(received[-1]),
                sha256=sha(path),
                max_age_ms=float(max(age)),
                p99_age_ms=float(np.percentile(age, 99)),
                max_prediction_ms=float(max(prediction) * 1000),
                frames_using_prediction=int(sum(prediction > 1e-8)),
                beyond_20ms=int(sum(age > 20)),
                beyond_25ms=int(sum(age > 25)),
                dropped_seconds=float(dropped[-1]),
                passed=bool(max(age) <= 25 and dropped[-1] == 0),
            )
        )
        if info.get("profile_steps"):
            profile = step_profile(project / f"steps{hz}.csv", count)
            runs[-1]["steps"] = profile
            runs[-1]["passed"] &= profile["misses_25ms"] == 0
    result = dict(
        scope=check_frames.__doc__,
        archive_sha256=info["archive"],
        trace_sha256=sha(trace),
        passed=all(r["passed"] for r in runs),
        runs=runs,
        rendering_tested=False,
    )
    (project / "timing.json").write_text(json.dumps(result, indent=2) + "\n")
    print(result)
    return result


def check(project, trace):
    info = json.loads((project / "snapshot.json").read_text())
    mode = (
        "live"
        if (project / "live-clock").exists()
        else "independent"
        if (project / "independent-clock").exists()
        else "frames"
        if (project / "frame-mode").exists()
        else "ticks"
    )
    if info.get("mode", mode) != mode:
        raise ValueError("Replay clock changed since staging")
    if bool(info.get("profile_steps")) != (project / "profile-steps").exists():
        raise ValueError("Step instrumentation changed since staging")
    report = json.loads((trace.parent / "plugin.json").read_text())
    if info["archive"] != report["archive_sha256"]:
        raise ValueError("Archive mismatch")
    if info["sources"]["Assets/Plugins/Linux/x86_64/libbobdil_fmi.so"] != report["plugin_sha256"]:
        raise ValueError("Native plugin mismatch")
    if info["commands"] != sha(trace) or info["harness"] != sha(
        project / "Assets/Editor/LiteDrivingReplay.cs"
    ):
        raise ValueError("Replay inputs or harness changed")
    if any(sha(project / n) != digest for n, digest in info["sources"].items()):
        raise ValueError("Source changed")
    native = np.load(trace)
    if bool(native.get("linear", False)) != bool(report.get("linear", False)):
        raise ValueError("Mismatched native interpolation policy")
    match = next((c for c in report["cases"] if c["case"] == trace.stem), None)
    if match is None or match.get("trace_sha256", info["commands"]) != info["commands"]:
        raise ValueError("Mismatched native trace")
    if not np.array_equal(native["commands"], np.loadtxt(project / "commands.csv", delimiter=",")):
        raise ValueError("Different command traces")
    if (project / "frame-mode").exists():
        return check_frames(project, info, trace, len(native["commands"]))
    samples = dict(zip(native["output_names"], native["raw"][1:].T, strict=False))
    runs = []
    for i in (1, 2):
        path = project / f"replay{i}.csv"
        data = np.loadtxt(path, delimiter=",")
        if not np.isfinite(data).all() or len(data) != len(native["commands"]):
            raise ValueError("Invalid worker responses")
        if not np.allclose(data[:, 0], np.arange(1, len(data) + 1) / 120, rtol=0, atol=1e-8):
            raise ValueError("Incorrect clock")
        lag = np.maximum(0, data[:, 1] - data[:, 0]) * 1000
        timing = {}
        if data.shape[1] == 8:
            delay = 1000 * (data[:, 7] - np.arange(len(data)) / 120)
            turnaround = 1000 * (data[:, 1] - data[:, 7])
            if min(delay) < -1e-5 or min(turnaround) < 0:
                raise ValueError("Invalid submission clock")
            peak_index = int(lag.argmax())
            timing = dict(
                max_input_delay_ms=float(max(delay)),
                max_turnaround_ms=float(max(turnaround)),
                worst_update=peak_index + 1,
                input_delay_at_worst_ms=float(delay[peak_index]),
                turnaround_at_worst_ms=float(turnaround[peak_index]),
            )
        delta = abs(
            data[:, 2:5]
            - np.column_stack(
                [
                    samples["chassis.core.velocity[1]"],
                    -samples["yawVel"],
                    samples["handwheelTorque"],
                ]
            )
        )
        peak = delta.max(axis=0)
        runs.append(
            dict(
                **timing,
                sha256=sha(path),
                updates=len(lag),
                max_lag_ms=float(max(lag)),
                p99_ms=float(np.percentile(lag, 99)),
                misses_20ms=int(sum(lag > 20)),
                misses_25ms=int(sum(lag > 25)),
                speed_error=float(peak[0]),
                yaw_rate_error=float(peak[1]),
                steering_torque_error=float(peak[2]),
                passed=bool(max(lag) <= 25 and np.all(peak <= [0.02, 0.005, 0.1])),
            )
        )
    result = dict(
        scope=__doc__,
        archive_sha256=info["archive"],
        trace_sha256=sha(trace),
        passed=all(r["passed"] for r in runs),
        runs=runs,
        rendering_tested=False,
    )
    (project / "timing.json").write_text(json.dumps(result, indent=2) + "\n")
    print(result)
    return result


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    for n in ("project", "trace"):
        p.add_argument(n, type=Path)
    raise SystemExit(0 if check(**vars(p.parse_args()))["passed"] else 1)
