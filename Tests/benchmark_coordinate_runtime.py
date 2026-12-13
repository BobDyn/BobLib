"""Repeated native throughput measurements with initialization and output separated.

Each process initializes once and integrates the complete replay without result
serialization. These phase totals measure throughput, not scheduled update latency.
Run trajectory equivalence separately with compare_full_coordinate_vehicles.py.
"""

import argparse
import hashlib
import json
import os
import platform
import re
import statistics
import subprocess
import time
from pathlib import Path

from compare_full_coordinate_vehicles import CASES


def measure(directory, executable, name, target, steer, stop, runtime_args, log_path):
    command = [str(directory / executable), "-noemit", f"-stopTime={stop}",
               "-stepSize=0.002", "-nlssMinSize=10000", "-nlssMaxDensity=0",
               "-lssMinSize=10000", "-lssMaxDensity=0",
               f"-override=driver.targetVel={target},driver.steerStart={steer}",
               "-output=driver.targetVel,driver.steerStart,terminationStatus",
               "-lv=LOG_STDOUT,LOG_ASSERT,LOG_STATS", *runtime_args]
    start = time.perf_counter()
    with log_path.open("w") as stream:
        result = subprocess.run(command, cwd=directory, stdout=stream,
                                stderr=subprocess.STDOUT, timeout=600, check=False)
    elapsed = time.perf_counter() - start
    log = log_path.read_text()
    assert result.returncode == 0 and "The simulation finished successfully" in log, log
    assert "LOG_ASSERT" not in log and "not possible to override" not in log, log
    for key, expected in [("driver.targetVel", target), ("driver.steerStart", steer),
                          ("terminationStatus", int(name == "standard_ramp"))]:
        values = re.findall(re.escape(key) + r"\s*=\s*([-+0-9.eE]+)", log)
        assert values and abs(float(values[-1]) - expected) < 1e-10, (key, log)
    end = float(re.findall(r"(?:^|\n)time=([-+0-9.eE]+)", log)[-1])
    assert (2 < end <= stop) if name == "standard_ramp" else abs(end-stop) < 1e-9
    timers = {label.strip(): float(value) for value, label in
              re.findall(r"\|\s*([0-9.eE+-]+)s\s*(?:\[[^\]]*\])?\s+([^\n]+)", log)}
    # Use the runtime's exclusive top-level phases. Jacobian timing is nested
    # within callbacks, so adding it here would double-count work.
    integration = sum(timers[key] for key in
                      ("steps", "solver (excl. callbacks)", "event-handling", "simulation"))
    return {"command": command, "wall_s": elapsed, "simulation_s": end,
            "runtime_timers_s": timers, "integration_phases_s": integration,
            "integration_per_simulation": integration/end, "log": str(log_path)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("candidate", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--reference-executable", default="candidate")
    parser.add_argument("--candidate-executable", default="candidate")
    parser.add_argument("--reference-arg", action="append", default=[])
    parser.add_argument("--candidate-arg", action="append", default=[])
    parser.add_argument("--repetitions", type=int, default=3)
    parser.add_argument("--cases", nargs="+", choices=[c[0] for c in CASES],
                        default=[c[0] for c in CASES])
    args = parser.parse_args()
    assert args.repetitions > 0
    logs = args.output.resolve().with_suffix("")
    logs.mkdir(parents=True, exist_ok=True)
    builds = {}
    for role in ("reference", "candidate"):
        directory = getattr(args, role).resolve()
        executable = getattr(args, role + "_executable")
        manifest = directory/"build.json"
        builds[role] = {"manifest": json.loads(manifest.read_text()) if manifest.exists() else None,"directory": str(directory), "executable": executable,
                        "executable_sha256": hashlib.sha256((directory/executable).read_bytes()).hexdigest(),
                        "build_script": (directory/"build.mos").read_text(),
                        "runtime_args": getattr(args, role + "_arg")}
    cpu_info = Path("/proc/cpuinfo")
    cpu_lines = cpu_info.read_text().splitlines() if cpu_info.exists() else []
    cpu = next((line.split(":", 1)[1].strip() for line in cpu_lines
                if line.startswith("model name")), platform.processor())
    affinity = sorted(os.sched_getaffinity(0)) if hasattr(os, "sched_getaffinity") else None
    report = {"cpu": cpu, "cpu_affinity": affinity, "scope": "Repeated initialized native replays with result output disabled. "
              "Integration phases include events and exclude initialization. "
              "No per-update latency or deadline qualification is inferred.",
              "platform": platform.platform(), "builds": builds, "cases": {}}
    for name, target, steer, stop in CASES:
        if name not in args.cases:
            continue
        records = {role: [] for role in builds}
        for repeat in range(args.repetitions):
            order = ("reference", "candidate") if repeat % 2 == 0 else ("candidate", "reference")
            for role in order:
                build = builds[role]
                records[role].append(measure(Path(build["directory"]), build["executable"],
                                            name, target, steer, stop, build["runtime_args"],
                                            logs/f"{name}-{role}-{repeat}.log"))
        summary = {role: {key: statistics.median(r[key] for r in runs)
                          for key in ("wall_s", "integration_phases_s", "integration_per_simulation")}
                   for role, runs in records.items()}
        report["cases"][name] = {"runs": records, "medians": summary}
        args.output.write_text(json.dumps(report, indent=2) + "\n")
        print(name, summary, flush=True)


if __name__ == "__main__":
    main()
