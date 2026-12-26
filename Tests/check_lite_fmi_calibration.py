"""Probe physical output changes for selected fixed vehicle parameters."""

import tool_paths  # noqa: F401

# isort: split
import argparse
import json
import tempfile
from pathlib import Path

import numpy as np
from build_lite_direct_fmu import REACTIONS, sha
from fmpy import extract, read_model_description
from fmpy.fmi2 import FMU2Slave

RATIO = "pVehicle.transmission.gearRatio"
PROBES = {
    RATIO: 4.0,
    "pVehicle.driveline.halfshaft.inertia": 0.035,
    "pVehicle.driveline.differential.preloadTorque": 5.0,
    "pVehicle.transmission.efficiency": 0.95,
    "pVehicle.motor.rotorJ": 0.027,
    "pVehicle.brakes.frontBrakeBias": 0.60,
    "pVehicle.chassis.frame.driverMass.m": 70.0,
    "pVehicle.chassis.frontAxle.steering.cFactor": 0.092,
    "pVehicle.chassis.rearAxle.tire.force.fxPure.PDX1": 2.4,
    "pVehicle.chassis.frontAxle.actuation.springFreeLength": 0.2,
    "pVehicle.chassis.frame.torsionalStiffness": 250000.0,
    "pVehicle.chassis.frontAxle.actuation.springTable[2,2]": 28000.0,
    "pVehicle.chassis.frontAxle.geometry.lowerFore_i[3]": 0.081,
    "pVehicle.chassis.frontAxle.stabilizer.barRate": 300.0,
    "pVehicle.chassis.frontAxle.tire.wheel.geometry.staticGamma": 0.5,
    "pVehicle.chassis.frontAxle.tire.wheel.geometry.staticAlpha": 0.5,
    "pVehicle.chassis.rearAxle.tire.wheel.geometry.staticAlpha": -0.25,
    "pVehicle.chassis.rearAxle.tire.wheel.geometry.staticGamma": -0.5,
    "pVehicle.driveline.differential.driveSideTorqueSign": -1.0,
    "pVehicle.chassis.frontAxle.tire.wheel.rotation.wheelJ": 0.024,
    "pVehicle.driveline.differential.driveLockingFraction": 0.22,
    "pVehicle.driveline.differential.coastLockingFraction": 0.3,
    "pVehicle.driveline.differential.slidingFrictionRatio": 0.9,
    "pVehicle.driveline.halfshaft.stiffness": 12000.0,
    "pVehicle.driveline.differential.driveTorqueBiasRatio": 4.0,
    "pVehicle.driveline.differential.coastTorqueBiasRatio": 4.0,
    "pVehicle.driveline.frontBrakeHalfshaft.inertia": 0.035,
}
SIGNALS = [
    "motor.w",
    "velX",
    "handwheelTorque",
    "yawVel",
    "Fz_FL",
    "Fz_RL",
    "chassis.tire3.Fx",
    "chassis.tire2.Fy",
    *REACTIONS,
]


def sample(archive, overrides):
    model = read_model_description(str(archive))
    vr = {v.name: v.valueReference for v in model.modelVariables}
    with tempfile.TemporaryDirectory() as d:
        extract(str(archive), d)
        s = FMU2Slave(
            guid=model.guid,
            unzipDirectory=d,
            modelIdentifier=model.coSimulation.modelIdentifier,
            instanceName="Probe",
        )
        s.instantiate()
        try:
            s.setupExperiment(startTime=0)
            if overrides:
                s.setReal([vr[k] for k in overrides], list(overrides.values()))
            s.enterInitializationMode()
            s.exitInitializationMode()
            if s.getReal([vr[k] for k in overrides]) != list(overrides.values()):
                raise RuntimeError("Override readback failed")
            y = []
            for i in range(60):
                s.setReal([0, 1, 2], [0.35 if i < 35 else 0, 0 if i < 35 else 0.25, 0.18])
                s.doStep(i / 120, 1 / 120)
                y.append(s.getReal([vr[n] for n in SIGNALS]))
            s.terminate()
            if not np.isfinite(y).all():
                raise RuntimeError("Nonfinite probe")
            return np.array(y)
        finally:
            s.freeInstance()


def run(archive, configured, output):
    baseline = sample(archive, {})
    recipe_trace = sample(configured, {})
    report = dict(scope=__doc__, base_sha256=sha(archive), recipe_sha256=sha(configured), probes={})
    import zipfile

    with zipfile.ZipFile(archive) as z:
        inactive = json.loads(z.read("resources/boblib-build.json"))["inactive_parameters"]
    editable = {
        v.name
        for v in read_model_description(str(archive)).modelVariables
        if v.causality == "parameter"
    }
    if editable.intersection(inactive):
        raise ValueError("Inactive parameter remains editable")
    report["excluded"] = inactive
    for name, value in PROBES.items():
        if name in inactive:
            continue
        try:
            actual = sample(archive, {name: value})
            diff = np.max(abs(actual - baseline), axis=0)
            report["probes"][name] = dict(
                value=value,
                peak_changes=dict(zip(SIGNALS, diff.tolist(), strict=False)),
                response_observed=bool(np.max(diff) > 1e-6),
            )
            print(name, max(diff), SIGNALS[np.argmax(diff)], flush=True)
            if name == RATIO:
                report["recipe_matches_override"] = bool(
                    np.array_equal(recipe_trace, actual) and max(diff) > 1e-6
                )
        except Exception as e:
            report["probes"][name] = dict(error=str(e))
            print(name, e, flush=True)
    with output.open("x") as f:
        json.dump(report, f, indent=2)
    return report


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    for key in ("archive", "configured", "output"):
        p.add_argument(key, type=Path)
    r = run(**vars(p.parse_args()))
    raise SystemExit(
        0
        if r.get("recipe_matches_override")
        and all(x.get("response_observed") for x in r["probes"].values())
        else 1
    )
