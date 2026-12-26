"""Compare the BobDIL command history against the continuously integrated vehicle."""

import tool_paths  # noqa: F401

# isort: split
import argparse
import csv
import json
import re
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import lite_dae_outputs as channels
import numpy as np
from build_lite_direct_fmu import REACTIONS, sha
from check_lite_bobdil_fmu import ramp_endpoints
from lite.bobdil import COMMANDS
from lite_reference import event_aligned_reference


def check(trace, build, output, reuse=None, full_mbd=False, solver="dassl", linear=False):
    output = output.resolve()
    build = build.resolve()
    output.mkdir(parents=True, exist_ok=False)
    data = np.load(trace)
    inputs = data["commands"]
    initial_velocity = float(data.get("initial_velocity", 0.0))
    if not np.isfinite(initial_velocity):
        raise ValueError("Invalid initial speed")
    if linear != bool(data.get("linear", False)):
        raise ValueError("Mismatched command interpolation policy")
    ticks = int(data.get("steering_ramp_ticks", int(linear)))
    if bool(ticks) != linear:
        raise ValueError("Inconsistent ramp duration")
    inputs = ramp_endpoints(inputs, ticks)
    if len(inputs) + 1 != len(data["raw"]):
        raise ValueError("Incomplete driver replay")
    times = np.arange(len(inputs) + 1) / 120
    if full_mbd:
        from check_lite_fmi_mbd import mapping

        columns = mapping()
    else:
        columns = {name: name for name in (*channels.RAW_NAMES, *REACTIONS)}
    columns.update({name: name for name in (*COMMANDS, "time")})
    xml = ET.parse(build / "Reference_init.xml")
    experiment = xml.find("DefaultExperiment")
    tolerance = "1e-9" if solver == "cvode" else "1e-10"
    experiment.attrib.update(
        startTime="0",
        stopTime=str(times[-1]),
        stepSize=str(1 / 1200),
        tolerance=tolerance,
        solver=solver,
        outputFormat="csv",
        variableFilter="^(" + "|".join(re.escape(n) for n in columns.values()) + ")$",
    )
    xml.write(output / "reference_init.xml")
    width = 1e-8
    with (output / "inputs.csv").open("w") as f:
        writer = csv.writer(f)
        writer.writerow(["time", *COMMANDS])
        if linear:
            writer.writerow([0, 0, 0, 0])
            writer.writerows([t, *sample] for t, sample in zip(times[1:], inputs, strict=False))
        else:
            writer.writerow([0, *inputs[0]])
            for i in range(1, len(inputs)):
                if not np.array_equal(inputs[i], inputs[i - 1]):
                    writer.writerow([times[i], *inputs[i - 1]])
                    writer.writerow([times[i] + width, *inputs[i]])
            writer.writerow([times[-1], *inputs[-1]])
    args = [
        str(build / "Reference"),
        "-f=" + str(output / "reference_init.xml"),
        f"-override=initialVel={initial_velocity:g}",
        "-output=initialVel",
        "-maxStepSize=0.001",
        "-csvInput=" + str(output / "inputs.csv"),
        "-r=" + str(output / "reference.csv"),
    ]
    if full_mbd:
        args.extend(
            [
                "-emit_protected",
                "-nlssMinSize=10000",
                "-nlssMaxDensity=0",
                "-lssMinSize=10000",
                "-lssMaxDensity=0",
            ]
        )
    if reuse:
        import shutil

        prior = json.loads((reuse / "comparison.json").read_text())
        if (
            initial_velocity != prior.get("initial_velocity", 0.0)
            or sha(reuse / "inputs.csv") != sha(output / "inputs.csv")
            or sha(reuse / "reference_init.xml") != sha(output / "reference_init.xml")
            or sha(reuse / "reference.csv") != prior["csv_sha256"]
            or sha(build / "Reference") != prior["binary_sha256"]
        ):
            raise ValueError("Reference replay changed")
        for name in ("run.log", "reference.csv"):
            shutil.copy2(reuse / name, output / name)
    else:
        with (output / "run.log").open("w") as log:
            subprocess.run(
                args, cwd=build, stdout=log, stderr=subprocess.STDOUT, check=True, timeout=1800
            )
    speed = re.search(r"\binitialVel=([0-9eE.+-]+)(?:\s|$)", (output / "run.log").read_text())
    if not speed or float(speed.group(1)) != initial_velocity:
        raise ValueError("Missing initialization override")
    with (output / "reference.csv").open() as f:
        rows = csv.DictReader(f)
        ref = {n: [] for n in columns}
        for row in rows:
            for n, source in columns.items():
                ref[n].append(float(row[source]))
    ref = {k: np.array(v) for k, v in ref.items()}
    observed = dict(zip(data["output_names"], data["raw"].T, strict=False))
    limits = {**channels.LIMITS, **{k: 0.1 for k in REACTIONS}}
    for signals in (ref, observed):
        signals.update(channels.normalize(signals))
    if ref["time"][-1] < times[-1] - 1e-9:
        raise ValueError("Short reference")

    def aligned(k):
        return event_aligned_reference(times, ref["time"], ref[k])

    command_error = max(np.max(abs(aligned(n)[1:] - inputs[:, i])) for i, n in enumerate(COMMANDS))
    errors = {n: abs(observed[n] - aligned(n)) for n in limits}
    maxima = {n: float(np.max(e)) for n, e in errors.items()}
    impulse = float(np.trapezoid(errors["steeringTorque"], times))
    failures = {k: v for k, v in maxima.items() if not v <= limits[k]}
    result = dict(
        scope=__doc__,
        reference="full_mbd" if full_mbd else "lite",
        solver=solver,
        tolerance=float(tolerance),
        initial_velocity=initial_velocity,
        trace_sha256=sha(trace),
        binary_sha256=sha(build / "Reference"),
        csv_sha256=sha(output / "reference.csv"),
        linear=linear,
        steering_ramp_ticks=ticks,
        transition_seconds=1 / 120 if linear else width,
        command_error=float(command_error),
        maximum_errors=maxima,
        limits=limits,
        steering_error_integral=impulse,
        failures=failures,
        passed=bool(command_error < 1e-6 and not failures and impulse <= 0.002),
    )
    (output / "comparison.json").write_text(json.dumps(result, indent=2) + "\n")
    print(result["passed"], command_error, impulse, failures)
    return result


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    for n in ("trace", "build", "output"):
        p.add_argument(n, type=Path)
    p.add_argument("--reuse", type=Path)
    p.add_argument(
        "--full-mbd", action="store_true", help="Use the assembled check_lite_fmi_mbd reference"
    )
    p.add_argument(
        "--linear",
        action="store_true",
        help="Use the piecewise-linear input policy recorded in the trace",
    )
    p.add_argument("--solver", choices=("dassl", "cvode"), default="dassl")
    raise SystemExit(0 if check(**vars(p.parse_args()))["passed"] else 1)
