#!/usr/bin/env python3
"""Benchmark complete native ramp, step and four-cycle sine maneuvers.

Supply a compiled VehicleSim-compatible binary. Compilation and reporting are
excluded from timing.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import os
import re
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path


def cases():
    result = []
    for speed in (12.5, 15, 17.5, 20):
        overrides = {
            "initialVel": speed,
            "driver.useMode": 0,
            "driver.steerStart": 2,
            "driver.targetAy": 18,
            "driver.handwheelRampRate": 0.06,
            "driver.enableNormalLoadSteerLimiter": False,
            "terminateOnTireLift": True,
            "tireLiftTerminateLoad": 75,
            "enableLinearityTermination": True,
            "linearityNonlinearityFraction": 0.2,
            "linearityReferenceAy": 4,
            "linearityEvaluationAyMargin": 0.75,
            "driver.linearitySlopeSamplePeriod": 0.2,
            "linearityHoldDuration": 0.05,
            "driver.velGain": 100,
            "driver.velTi": 2,
        }
        result.append(dict(name=f"ramp-{speed:g}", kind="ramp", stop=45, overrides=overrides))
    for speed in (15, 20):
        result.append(
            dict(
                name=f"step-{speed}",
                kind="step",
                stop=6,
                overrides={
                    "initialVel": speed,
                    "driver.useMode": 2,
                    "driver.steerStart": 1,
                    "driver.frRampSteerHeight": math.radians(5),
                    "driver.stepDuration": 0.02,
                },
            )
        )
        for frequency in (0.5, 0.75, 1):
            result.append(
                dict(
                    name=f"sine-{speed}-{frequency:g}",
                    kind="sine",
                    stop=round(1 + 4 / frequency + 0.001, 3),
                    overrides={
                        "initialVel": speed,
                        "driver.useMode": 1,
                        "driver.steerStart": 1,
                        "driver.steerAmp": math.radians(5),
                        "driver.steerFreq": frequency,
                    },
                )
            )
    return result


def audit(work, case):
    log = (work / "run.log").read_text(errors="replace")
    messages = {
        "Reached steering lateral-gain loss threshold": "linearity_limit",
        "Reached open-loop ramp-steer QSS plateau": "settled",
        "Reached open-loop step-steer steady-state": "settled",
        "BOBLIB_SETTLING_TIMEOUT:": "settling_timeout",
        "BOBLIB_TIRE_LOAD_LIMIT:": "tire_load_limit",
        "BOBLIB_SIDESLIP_LIMIT:": "sideslip_limit",
    }
    reason = next((value for key, value in messages.items() if key in log), None)
    finite, last, maximum_command, minimum_load = True, {}, 0.0, math.inf
    required = {
        "time",
        "accX",
        "accY",
        "velX",
        "yawVel",
        "roll",
        "sideslip",
        "frSteerCmd",
        "handwheelTorque",
        "handwheelAngle",
        "Fz_FL",
        "Fz_FR",
        "Fz_RL",
        "Fz_RR",
    }
    path = work / "result.csv"
    if path.exists():
        with path.open() as file:
            reader = csv.DictReader(file)
            finite = required <= set(reader.fieldnames or [])
            for row in reader:
                if any(row.get(key) is None for key in required):
                    finite = False
                    break
                last = {key: float(row[key]) for key in required}
                finite &= all(math.isfinite(value) for value in last.values())
                maximum_command = max(maximum_command, abs(last["frSteerCmd"]))
                minimum_load = min(
                    minimum_load, *(last[f"Fz_{wheel}"] for wheel in ("FL", "FR", "RL", "RR"))
                )
    reached = last.get("time", 0) >= case["stop"] - 1e-6
    reason = reason or ("completed_horizon" if reached else "incomplete")
    native_success = "The simulation finished successfully." in log
    chatter = "Chattering detected" in log
    ignored = bool(re.search("override variable name not found|override.*not.*found", log, re.I))
    recognized = (
        reason
        in {
            "step": {"settled", "completed_horizon"},
            "sine": {"completed_horizon"},
            "ramp": {
                "linearity_limit",
                "settled",
                "completed_horizon",
                "tire_load_limit",
                "sideslip_limit",
            },
        }[case["kind"]]
    )
    stats = {}
    if "### STATISTICS ###" in log:
        for key, pattern in (
            ("state_events", r"(\d+) state events"),
            ("convergence_failures", r"(\d+) convergence test failures"),
        ):
            match = re.search(pattern, log)
            stats[key] = int(match[1]) if match else None
    return dict(
        termination_reason=reason,
        native_success=native_success,
        chattering=chatter,
        finite=finite,
        final=last,
        min_tire_load_N=minimum_load if last else None,
        max_abs_steer_command=maximum_command,
        **stats,
        solver_completed=bool(
            case.get("exit_code") == 0
            and native_success
            and finite
            and last
            and maximum_command > 0
            and recognized
            and not chatter
            and not ignored
        ),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build-dir", required=True, type=Path)
    parser.add_argument("--executable", default="vehicle")
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--nls", choices=("default", "hybrid", "kinsol"), default="default")
    parser.add_argument("--cases", nargs="+")
    parser.add_argument(
        "--negative", action="store_true", help="Reverse step/sine command; ramps unchanged"
    )
    parser.add_argument("--tolerance", default=1e-6, type=float)
    parser.add_argument("--timeout", default=180.0, type=float)
    args = parser.parse_args()
    selected = cases()
    if args.cases:
        unknown = set(args.cases) - {case["name"] for case in selected}
        if unknown:
            parser.error(f"Unknown cases: {sorted(unknown)}")
        selected = [case for case in selected if case["name"] in args.cases]
    if not all(math.isfinite(x) and x > 0 for x in (args.tolerance, args.timeout)):
        parser.error("Tolerance and timeout must be positive")
    build = args.build_dir.resolve()
    binary = build / args.executable
    xml = build / (args.executable.removesuffix(".exe") + "_init.xml")
    variables = {v.attrib["name"]: v for v in ET.parse(xml).findall(".//ScalarVariable")}
    env = os.environ.copy()
    env.update(OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1")
    args.output.mkdir(parents=True, exist_ok=False)
    output = args.output.resolve()
    report = dict(
        binary_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),
        init_sha256=hashlib.sha256(xml.read_bytes()).hexdigest(),
        nls=args.nls,
        tolerance=args.tolerance,
        case_timeout_s=args.timeout,
        execution="serial cold starts; one BLAS/OMP thread",
        cases=[],
    )
    for case in selected:
        if args.negative and case["kind"] != "ramp":
            key = "driver.steerAmp" if case["kind"] == "sine" else "driver.frRampSteerHeight"
            case["overrides"][key] *= -1
            case["name"] += "-negative"
        work = output / case["name"]
        work.mkdir()
        for key in case["overrides"]:
            if key not in variables or variables[key].get("isValueChangeable") != "true":
                raise ValueError(f"Unproven runtime override: {key}")
        override = work / "overrides.txt"
        override.write_text(
            "".join(f"{key}={str(value).lower()}\n" for key, value in case["overrides"].items())
        )
        step = 0.0025 if case["kind"] == "ramp" else 0.001
        command = [
            binary.as_posix(),
            f"-overrideFile={override}",
            f"-r={work / 'result.csv'}",
            "-startTime=0",
            f"-stopTime={case['stop']}",
            f"-stepSize={step}",
            "-s=dassl",
            f"-tolerance={args.tolerance}",
            "-jacobian=internalNumerical",
            "-lv=LOG_STATS",
            "-noEventEmit",
            "-variableFilter=time|terminationStatus|frSteerCmd|handwheelTorque|handwheelAngle|accX|accY|Fz_.*|roll|sideslip|velX|yawVel",
        ]
        if args.nls != "default":
            command.append(f"-nls={args.nls}")
        if case["kind"] == "ramp":
            command.append("-ls=totalpivot")
        case["command"] = command
        started = time.perf_counter()
        with (work / "run.log").open("w") as file:
            try:
                case["exit_code"] = subprocess.run(
                    command,
                    cwd=build,
                    env=env,
                    stdout=file,
                    stderr=subprocess.STDOUT,
                    timeout=args.timeout,
                ).returncode
            except subprocess.TimeoutExpired:
                case["timed_out"] = True
        case["wall_s"] = time.perf_counter() - started
        case.update(audit(work, case))
        report["cases"].append(case)
        (output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
        print(
            case["name"],
            round(case["wall_s"], 3),
            case["termination_reason"],
            case["solver_completed"],
            flush=True,
        )
    return 0 if all(case["solver_completed"] for case in report["cases"]) else 1


if __name__ == "__main__":
    sys.exit(main())
