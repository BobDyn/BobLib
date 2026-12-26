"""Replay linear driver ramps through FMI against the continuous vehicle reference."""

import tool_paths  # noqa: F401

# isort: split
import argparse
import csv
import json
import tempfile
from pathlib import Path

import lite_dae_outputs as channels
import numpy as np
from build_lite_direct_fmu import REACTIONS, sha
from fmpy import extract, read_model_description
from fmpy.fmi2 import FMU2Slave
from lite_reference import CASES, ROOT, event_aligned_reference


def run(archive, output, rate=240, references=ROOT / "Build"):
    model = read_model_description(str(archive))
    vr = {v.name: v.valueReference for v in model.modelVariables}
    output.mkdir(parents=True, exist_ok=False)
    result = dict(archive_sha256=sha(archive), scope=__doc__, rate_hz=rate, cases=[])
    with tempfile.TemporaryDirectory(prefix="Lite replay ") as folder:
        extract(str(archive), folder)
        slave = FMU2Slave(
            guid=model.guid,
            unzipDirectory=folder,
            modelIdentifier=model.coSimulation.modelIdentifier,
            instanceName="Accuracy",
        )
        slave.instantiate()
        try:
            for name, duration, a, b, s, reference, overrides in CASES:
                folder_ref = references / reference
                path = folder_ref / "reference.csv"
                meta = json.loads((folder_ref / "report.json").read_text())
                if (
                    not meta["completed"]
                    or sha(path) != meta["artifact_sha256"]["reference.csv"]
                    or meta.get("effective_overrides", {}) != overrides
                    or (
                        "effective_overrides" not in meta
                        and any(x.startswith("-override") for x in meta["command"])
                    )
                ):
                    raise ValueError("Reference mismatch")
                with path.open() as f:
                    reader = csv.DictReader(f)
                    commands = [
                        "acceleratorPedalCommand",
                        "brakePedalCommand",
                        "steeringAngleCommand",
                    ]
                    data = {k: [] for k in ("time", *commands, *channels.RAW_NAMES)}
                    for row in reader:
                        for k in data:
                            data[k].append(float(row[k]))
                data = {k: np.array(v) for k, v in data.items()}
                times = data["time"]
                if any(
                    np.max(abs(data[k] - v * np.clip((times - 0.01) / 0.01, 0, 1))) > 1e-10
                    for k, v in zip(commands, [a, b, s], strict=False)
                ):
                    raise ValueError("Reference command mismatch")
                expected = channels.normalize(data)
                slave.setupExperiment(startTime=0)
                if overrides:
                    slave.setReal([vr[n] for n in overrides], list(overrides.values()))
                slave.enterInitializationMode()
                slave.exitInitializationMode()
                grid = np.arange(rate * duration + 1) / rate
                raw_list = [*channels.RAW_NAMES, *REACTIONS]
                refs = [vr[k] for k in raw_list]
                observed = [slave.getReal(refs)]
                target = np.array([a, b, s])
                for left, right in zip(grid, grid[1:], strict=False):
                    stops = [left] + [x for x in (0.01, 0.02) if left < x < right] + [right]
                    for start, end in zip(stops, stops[1:], strict=False):
                        slave.setReal(
                            [vr[k] for k in commands], target * np.clip((start - 0.01) / 0.01, 0, 1)
                        )
                        if 0.01 <= start < 0.02:
                            slave.setRealInputDerivatives(
                                [vr[k] for k in commands], [1] * 3, target / 0.01
                            )
                        slave.doStep(float(start), float(end - start))
                    observed.append(slave.getReal(refs))
                slave.terminate()
                slave.reset()
                raw = np.asarray(observed)
                np.savez(output / (name + ".npz"), time=grid, values=raw, names=raw_list)
                actual = channels.normalize(dict(zip(raw_list, raw.T, strict=False)))
                errors = {
                    n: abs(actual[n] - event_aligned_reference(grid, times, expected[n]))
                    for n in channels.NAMES
                }
                maxima = {n: float(max(e)) for n, e in errors.items()}
                impulse = float(np.trapezoid(errors["steeringTorque"], grid))
                passed = bool(
                    np.isfinite(raw).all()
                    and all(v <= channels.LIMITS[k] for k, v in maxima.items())
                    and impulse <= 0.002
                )
                result["cases"].append(
                    dict(
                        case=name,
                        passed=passed,
                        reference_sha256=sha(path),
                        max_errors=maxima,
                        steering_error_integral=impulse,
                    )
                )
                print(
                    name,
                    passed,
                    impulse,
                    {k: v for k, v in maxima.items() if v > channels.LIMITS[k]},
                    flush=True,
                )
        finally:
            slave.freeInstance()
    result["passed"] = all(c["passed"] for c in result["cases"])
    (output / "accuracy.json").write_text(json.dumps(result, indent=2) + "\n")
    return result


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    for n in ("archive", "output"):
        p.add_argument(n, type=Path)
    p.add_argument("--references", type=Path, default=ROOT / "Build")
    p.add_argument("--rate", type=int, choices=(120, 240), default=240)
    raise SystemExit(0 if run(**vars(p.parse_args()))["passed"] else 1)
