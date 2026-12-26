"""Measure one-at-a-time output sensitivity of each fixed Lite driver parameter."""

import tool_paths  # noqa: F401

# isort: split
import argparse
import json
import re
import tempfile
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from pathlib import Path

import numpy as np
from build_lite_direct_fmu import sha
from fmpy import extract, read_model_description
from fmpy.fmi2 import FMU2Slave
from lite.bobdil import COMMANDS


def perturb(field):
    value = float(field.start)
    if field.name.endswith(("driveSideTorqueSign", "motorSpeedSign")):
        return -value
    lower = float(field.min) if field.min is not None else -np.inf
    upper = float(field.max) if field.max is not None else np.inf
    for delta in (max(abs(value) * 0.005, 1e-5), -max(abs(value) * 0.005, 1e-5)):
        if lower <= value + delta <= upper:
            return value + delta
    raise ValueError(f"No admissible perturbation for {field.name}")


def groups(parameters):
    """Vary both entries of symmetric tensors to retain physical inertias."""
    visited = set()
    for name, field in parameters.items():
        if name in visited:
            continue
        changes = {name: perturb(field)}
        match = re.fullmatch(r"(.+\.inertia)\[([123]),([123])\]", name)
        if match:
            base, i, j = match.groups()
            mirror = f"{base}[{j},{i}]"
            # Preserve the small rounding differences in the original records.
            delta = changes[name] - float(field.start)
            changes[mirror] = float(parameters[mirror].start) + delta
        visited.update(changes)
        yield changes


def simulate(changes, *, directory, guid, identifier, refs, outputs):
    slave = FMU2Slave(
        guid=guid, unzipDirectory=directory, modelIdentifier=identifier, instanceName="Sensitivity"
    )
    slave.instantiate()
    try:
        slave.setupExperiment(startTime=0)
        keys = [refs[n] for n in changes]
        if changes:
            slave.setReal(keys, list(changes.values()))
        slave.enterInitializationMode()
        slave.exitInitializationMode()
        if changes and slave.getReal(keys) != list(changes.values()):
            raise ValueError("Different override readback")
        inputs = [refs[n] for n in COMMANDS]
        values = [slave.getReal(outputs)]
        for i in range(30):
            slave.setReal(inputs, [0.35, 0.0, 0.18] if i < 16 else [0.0, 0.25, 0.18])
            slave.doStep(i / 120, 1 / 120)
            values.append(slave.getReal(outputs))
        slave.terminate()
        if not np.isfinite(values).all():
            raise ValueError("Nonfinite trajectory")
        return np.asarray(values)
    finally:
        slave.freeInstance()


def probe(changes, *, sample, baseline, names):
    try:
        difference = np.max(abs(sample(changes) - baseline), axis=0)
        i = int(difference.argmax())
        peak = float(difference[i])
        return dict(
            changes=changes,
            peak=peak,
            output=names[i],
            status="observed" if peak > 1e-6 else "unresolved",
        )
    except Exception as exc:
        return dict(changes=changes, status="rejected", error=str(exc))


def run(archive, output, jobs):
    model = read_model_description(str(archive))
    refs = {v.name: v.valueReference for v in model.modelVariables}
    names = [v.name for v in model.modelVariables if v.causality == "output"]
    parameters = {v.name: v for v in model.modelVariables if v.causality == "parameter"}
    cases = list(groups(parameters))
    with tempfile.TemporaryDirectory() as directory:
        extract(str(archive), directory)
        sample = partial(
            simulate,
            directory=directory,
            guid=model.guid,
            identifier=model.coSimulation.modelIdentifier,
            refs=refs,
            outputs=[refs[n] for n in names],
        )
        baseline = sample({})
        if not np.array_equal(sample({}), baseline):
            raise ValueError("Nonrepeatable baseline")
        test = partial(probe, sample=sample, baseline=baseline, names=names)
        results = []
        with ProcessPoolExecutor(max_workers=jobs) as pool:
            for result in pool.map(test, cases, chunksize=4):
                results.append(result)
                if len(results) % 100 == 0:
                    print(len(results), "of", len(cases), flush=True)
    counts = Counter(r["status"] for r in results for _ in r["changes"])
    report = dict(
        archive_sha256=sha(archive),
        script_sha256=sha(Path(__file__)),
        scope="8 m/s drive and brake while steering, 30 updates at 120 Hz. "
        "Symmetric inertia entries vary together. Unresolved includes "
        "conditional parameters and effects below the 1e-6 output threshold.",
        parameters=len(parameters),
        outputs=len(names),
        counts=counts,
        probes=results,
    )
    with output.open("x") as stream:
        json.dump(report, stream, indent=2)
        stream.write("\n")
    print(counts)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--jobs", type=int, default=4)
    run(**vars(parser.parse_args()))
