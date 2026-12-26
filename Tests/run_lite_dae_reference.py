"""Run a frozen continuous Modelica executable with matched DAE screen inputs."""

import tool_paths  # noqa: F401

# isort: split
import argparse
import csv
import hashlib
import json
import re
import subprocess
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import lite_dae_outputs
from lite_dae_calibration import load_overrides, validate_overrides


def run(
    build,
    output,
    duration=1,
    rate=9600,
    accelerator=0,
    brake=0.3,
    steering=0.08,
    ramp_start=0.01,
    ramp_duration=0.01,
    overrides=None,
):
    build, output = Path(build).resolve(), Path(output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    source = build / "Reference_init.xml"
    overrides = validate_overrides(source, overrides)
    xml = ET.parse(source)
    experiment = xml.find("DefaultExperiment")
    for key, value in dict(
        startTime=0,
        stopTime=duration,
        stepSize=1 / rate,
        tolerance=1e-10,
        solver="dassl",
        outputFormat="csv",
    ).items():
        experiment.set(key, str(value))
    # Include command knots on the reference output mesh. Interpolating through
    # a derivative discontinuity can create a false steering-torque error.
    for knot in (ramp_start, ramp_start + ramp_duration):
        if abs(knot * rate - round(knot * rate)) > 1e-8:
            raise ValueError("Reference sampling must include every command knot")
    names = set(lite_dae_outputs.RAW_NAMES) | {
        "time",
        "acceleratorPedalCommand",
        "brakePedalCommand",
        "steeringAngleCommand",
    }
    names.update(
        n.get("name") for n in xml.findall(".//ScalarVariable") if n.get("classType") == "rSta"
    )
    names.update(overrides)
    experiment.set("variableFilter", "^(" + "|".join(re.escape(n) for n in sorted(names)) + ")$")
    xml.write(output / "reference_init.xml")
    with (output / "inputs.csv").open("w") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            ["time", "acceleratorPedalCommand", "brakePedalCommand", "steeringAngleCommand"]
        )
        for t in sorted({0, ramp_start, ramp_start + ramp_duration, duration}):
            fraction = min(1, max(0, (t - ramp_start) / ramp_duration))
            writer.writerow([t, accelerator * fraction, brake * fraction, steering * fraction])
    command = [
        str(build / "Reference"),
        "-f=" + str(output / "reference_init.xml"),
        "-csvInput=" + str(output / "inputs.csv"),
        "-r=" + str(output / "reference.csv"),
    ]
    if overrides:
        command.append(
            "-override=" + ",".join(f"{key}={value:.17g}" for key, value in overrides.items())
        )
        command.append("-output=" + ",".join(overrides))
    start = time.perf_counter()
    with (output / "reference.log").open("w") as log:
        result = subprocess.run(
            command, cwd=build, stdout=log, stderr=subprocess.STDOUT, timeout=600
        )
    log_text = (output / "reference.log").read_text()
    effective_overrides = {}
    for name in overrides:
        matches = re.findall(r"(?:^|,)" + re.escape(name) + r"=([^,\s]+)", log_text, re.MULTILINE)
        if matches:
            effective_overrides[name] = float(matches[-1])
    matched = effective_overrides == overrides
    report = dict(
        completed=result.returncode == 0 and matched,
        command=command,
        overrides=overrides,
        effective_overrides=effective_overrides,
        wall_seconds=time.perf_counter() - start,
        source_binary_sha256=hashlib.sha256((build / "Reference").read_bytes()).hexdigest(),
        source_initialization_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
        artifact_sha256={
            p.name: hashlib.sha256(p.read_bytes()).hexdigest()
            for p in output.iterdir()
            if p.suffix in (".xml", ".csv")
        },
    )
    (output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(report)
    result.check_returncode()
    if not matched:
        raise RuntimeError("Reference runtime did not confirm every requested parameter override")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("build", "output"):
        parser.add_argument(name, type=Path)
    parser.add_argument(
        "--overrides",
        type=load_overrides,
        help="JSON file of editable Real initialization parameters",
    )
    for name, value in dict(
        duration=1,
        rate=9600,
        accelerator=0,
        brake=0.3,
        steering=0.08,
        ramp_start=0.01,
        ramp_duration=0.01,
    ).items():
        parser.add_argument("--" + name.replace("_", "-"), type=float, default=value)
    args = parser.parse_args()
    if (
        args.duration <= 0
        or args.rate <= 0
        or args.ramp_start < 0
        or args.ramp_duration <= 0
        or args.ramp_start + args.ramp_duration > args.duration
    ):
        parser.error("Invalid sampling or ramp bounds")
    run(**vars(args))
