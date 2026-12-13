"""Run independently integrated full vehicles from matched compiled executables.

The build directories must contain reference/candidate executables using a
matched public output filter. Solver overrides are recorded in each result. Compilation is excluded from timing.
"""

import argparse
import csv
import hashlib
import json
import math
import platform
import re
import subprocess
import time
from pathlib import Path

import numpy as np

CASES = [("hold_speed", 15, 20, 2), ("acceleration", 20, 20, 2),
         ("braking", 10, 20, 2), ("steering", 15, 0.2, 2),
         ("standard_ramp", 15, 2, 10)]
# Absolute trajectory tolerances in the signals' SI units, with numerical
# differences from adaptive integration allowed at the requested 1e-8 tolerance.
LIMITS = {"velX": 2e-4, "velY": 2e-4, "accX": 2e-3, "accY": 2e-3,
          "yawVel": 2e-4, "roll": 2e-5, "sideslip": 2e-5,
          "handwheelAngle": 2e-5, "handwheelTorque": 2e-2,
          "leftSteerAngle": 2e-5, "rightSteerAngle": 2e-5,
          "Fz_FL": 0.2, "Fz_FR": 0.2, "Fz_RL": 0.2, "Fz_RR": 0.2}


def run(directory, executable, name, target, steer, stop, runtime_args=(), artifact_prefix=""):
    """Run one maneuver, validating completion and retaining all artifacts."""
    result_name = artifact_prefix + name
    command = [str(directory / executable), f"-r={result_name}.csv", f"-stopTime={stop}",
               "-stepSize=0.002", "-nlssMinSize=10000", "-nlssMaxDensity=0",
               "-lssMinSize=10000", "-lssMaxDensity=0", f"-override=driver.targetVel={target},driver.steerStart={steer}",
               "-output=driver.targetVel,driver.steerStart", "-lv=LOG_STDOUT,LOG_ASSERT,LOG_STATS"]
    command.extend(runtime_args)
    started = time.perf_counter()
    with (directory / f"{result_name}.log").open("w") as log:
        result = subprocess.run(command, cwd=directory, stdout=log, stderr=subprocess.STDOUT,
                                timeout=600, check=False)
    elapsed = time.perf_counter() - started
    log = (directory / f"{result_name}.log").read_text()
    assert result.returncode == 0 and "The simulation finished successfully" in log, log
    assert "LOG_ASSERT" not in log and "not possible to override" not in log, log
    for key, expected in [("driver.targetVel", target), ("driver.steerStart", steer)]:
        values = re.findall(re.escape(key) + r"\s*=\s*([-+0-9.eE]+)", log)
        assert values and abs(float(values[-1]) - expected) < 1e-10, (key, log)
    with (directory / f"{result_name}.csv").open() as stream:
        rows = [{k: float(v) for k, v in row.items()} for row in csv.DictReader(stream)]
    assert rows
    if name == "standard_ramp":
        assert 2 < rows[-1]["time"] <= stop and rows[-1]["terminationStatus"] == 1
    else:
        assert abs(rows[-1]["time"] - stop) < 1e-9
        assert all(row["terminationStatus"] == 0 for row in rows)
    assert all(math.isfinite(v) for row in rows for v in row.values())
    assert min(row[k] for row in rows for k in LIMITS if k.startswith("Fz_")) > 0
    timers = {label.strip(): float(value) for value, label in
              re.findall(r"\|\s*([0-9.eE+-]+)s\s*(?:\[[^\]]*\])?\s+([^\n]+)", log)}
    counts = {label: int(value) for value, label in
              re.findall(r"\|\s*(\d+) (steps taken|calls of functionODE|evaluations of jacobian|state events|time events)", log)}
    return rows, {"runtime_timers_s": timers, "solver_counts": counts, "wall_s": elapsed, "simulation_s": rows[-1]["time"], "wall_per_simulation": elapsed / rows[-1]["time"],
                  "command": command, "log": str(directory / f"{result_name}.log")}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("candidate", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--reference-executable", default="reference")
    parser.add_argument("--candidate-executable", default="candidate")
    parser.add_argument("--reference-arg", action="append", default=[])
    parser.add_argument("--candidate-arg", action="append", default=[])
    parser.add_argument("--source-root", type=Path, default=Path(__file__).resolve().parents[1],
                        help="Root of the frozen BobLib source tree used to build both vehicles")
    args = parser.parse_args()
    root = args.source_root.resolve()
    digest = hashlib.sha256()
    sources = list((root / "BobLib").rglob("*.mo")) + list((root / "BobLib/Resources/Include").rglob("*.h"))
    for path in sorted(sources):
        digest.update(str(path.relative_to(root)).encode())
        digest.update(path.read_bytes())
    report = {"model_source_sha256": digest.hexdigest(),
              "platform": platform.platform(),
              "compiler": subprocess.check_output(["omc", "--version"], text=True).strip(),
              "build_identity": {role: {
                  "executable_sha256": hashlib.sha256((directory/executable).read_bytes()).hexdigest(),
                  "manifest": json.loads((directory/"build.json").read_text()) if (directory/"build.json").exists() else None,
                  "legacy_source_identity": (directory/"source.sha256").read_text() if (directory/"source.sha256").exists() else None}
                  for role, directory, executable in [("reference", args.reference, args.reference_executable),
                                                       ("candidate", args.candidate, args.candidate_executable)]},
              "build_scripts": {name: (directory / "build.mos").read_text()
                                for name, directory in [("reference", args.reference), ("candidate", args.candidate)]},
              "build_model_sources": {name: {p.name: p.read_text() for p in sorted(directory.glob("*.mo"))}
                                      for name, directory in [("reference", args.reference), ("candidate", args.candidate)]},
              "timing_scope": "Whole executable, including initialization and CSV output, excluding compilation",
              "executables": {"reference": args.reference_executable, "candidate": args.candidate_executable},
              "absolute_trajectory_limits": LIMITS, "cases": {}}
    for name, target, steer, stop in CASES:
        reference, rt = run(args.reference.resolve(), args.reference_executable, name, target, steer, stop, args.reference_arg, args.output.stem + "-")
        candidate, ct = run(args.candidate.resolve(), args.candidate_executable, name, target, steer, stop, args.candidate_arg, args.output.stem + "-")
        end_time = min(reference[-1]["time"], candidate[-1]["time"])
        reference = [r for r in reference if r["time"] <= end_time]
        times = np.asarray([r["time"] for r in reference])
        ctms = np.asarray([r["time"] for r in candidate])
        errors = {k: float(np.max(np.abs(np.asarray([r[k] for r in reference]) -
                      np.interp(times, ctms, [r[k] for r in candidate])))) for k in LIMITS}
        report["cases"][name] = {"reference": rt, "candidate": ct, "max_absolute_error": errors,
                                  "termination_time_difference_s": abs(rt["simulation_s"]-ct["simulation_s"]),
                                  "passed": all(errors[k] < LIMITS[k] for k in LIMITS) and
                                  abs(rt["simulation_s"]-ct["simulation_s"]) < 0.01}
        args.output.write_text(json.dumps(report, indent=2) + "\n")
        print(name, report["cases"][name], flush=True)
    if not all(case["passed"] for case in report["cases"].values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
