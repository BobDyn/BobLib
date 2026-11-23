"""Prepare a diagnostic loaded-corner fixture from a native MAT trajectory.

This projects a measured trajectory point into normal Modelica initial equations;
it is not an exact trim solver or a generic runtime checkpoint. Transient tires
retain their quasistatic initialization. Preserve the source trajectory and its
approach history. The generated fixture evaluates only sequence point 2 at Ay=2,
using the 4->2 reference path at 15 m/s and snapshot time 11.95 s.
"""

import argparse
from pathlib import Path

import numpy as np
from scipy.io import loadmat


def read_snapshot(path, time):
    data = loadmat(path, chars_as_strings=False)
    times = data["data_2"][0]
    if not np.any(np.isclose(times, time, rtol=0, atol=1e-9)):
        raise ValueError("The snapshot must be an emitted trajectory sample")
    names = ["".join(c).rstrip("\x00 ") for c in data["name"].T]
    snapshot = {}
    for i, name in enumerate(names):
        block, index = data["dataInfo"][:2, i]
        if block == 0:
            continue
        array = data[f"data_{block}"]
        snapshot[name] = float(np.interp(time, array[0], array[abs(index) - 1]) * np.sign(index))
    return snapshot


def fixture(a):
    def v(k):
        return format(a[k], ".17g")

    def vec(prefix):
        return "{" + ",".join(v(f"{prefix}[{i}]") for i in range(1, 4)) + "}"

    for i in range(1, 4):
        a[f"chassis.cgFreeMotion.w_rel_a[{i}]"] = sum(
            a[f"chassis.cgFreeMotion.R_rel.T[{j},{i}]"] * a[f"chassis.cgFreeMotion.w_rel_b[{j}]"]
            for j in range(1, 4)
        )
    mods = []
    mods.append(
        "cgFreeMotion(r_rel_a(start="
        + vec("chassis.cgFreeMotion.r_rel_a")
        + "), angles_start="
        + vec("chassis.cgFreeMotion.phi")
        + ", w_rel_a_start="
        + vec("chassis.cgFreeMotion.w_rel_a")
        + ", v_rel_a(start="
        + vec("chassis.cgFreeMotion.v_rel_a")
        + "))"
    )
    wheels = []
    for ax in ["frAxleDW", "rrAxleDW"]:
        parts = []
        for side in ["left", "right"]:
            prefix = f"chassis.{ax}.{side}"
            wheels.append(v(prefix + "Tire.wheelModel.hubAxis.w"))
            parts.append(
                f"{side}Tire(wheelModel(hubAxis(phi(start={v(prefix + 'Tire.wheelModel.hubAxis.phi')}))))"
            )
            parts.append(
                f"{side}WishboneUprightLoop(lowerJoint_i(w(start={v(prefix + 'WishboneUprightLoop.lowerJoint_i.w')})))"
            )
        mods.append(ax + "(" + ",".join(parts) + ")")
    mods.append("initialWheelAngularVelocities={" + ",".join(wheels) + "}")
    mods.append(
        "spaceFrame(torsionalRevolute(phi(start="
        + v("chassis.spaceFrame.torsionalRevolute.phi")
        + ",fixed=true),w(start="
        + v("chassis.spaceFrame.torsionalRevolute.w")
        + ")))"
    )
    pose = []
    for label, ax, side in [
        ("frontLeft", "frAxleDW", "left"),
        ("frontRight", "frAxleDW", "right"),
        ("rearLeft", "rrAxleDW", "left"),
        ("rearRight", "rrAxleDW", "right"),
    ]:
        pose.append(
            label + "LowerArmAngle=" + v(f"chassis.{ax}.{side}WishboneUprightLoop.lowerJoint_i.phi")
        )
    drive = ["initialOutputAngularVelocity=" + v("driveline.diffInputRotor.w")]
    for side in ["left", "right"]:
        prefix = f"driveline.{side}Halfshaft"
        drive.append(
            side
            + "Halfshaft(initialTwist="
            + v(prefix + ".compliance.phi_rel")
            + ",initialAngularVelocity="
            + v(prefix + ".rotor.w")
            + ",transport(articulationAngle(start="
            + v(prefix + ".transport.articulationAngle")
            + ")))"
        )
    driver = []
    for k in [
        "steadyStateAyIntegral",
        "steadyStateSteerCmd",
        "steadyStateSteerDemand",
        "steadyStateSteerRequest",
        "steadyStateIntegralCandidate",
    ]:
        driver.append(k + "(start=" + v("driver." + k) + ")")
    driver.append("speedPI(y_start=" + v("driver.speedPI.y") + ")")
    model = (
        "model LoadedCornerVehicle\n model LoadedChassis\n extends BobLib.Chassis.DoubleWishbone("
        + ",".join(mods)
        + ");\n end LoadedChassis;\n model LoadedDriver\n extends BobLib.Drivers.StandardDriver("
        + ",".join(driver)
        + ");\n end LoadedDriver;\n extends BobLib.Experiments.Standards.VehicleSim(\n"
        + ",\n".join(
            [
                "redeclare LoadedChassis chassis(redeclare record ChassisRecord = VehicleRecord.ChassisRecord,pChassis=pVehicle.chassis,chassisReferencePosition=pInitialization.chassisReferencePosition,chassisReferenceAngles=pInitialization.chassisReferenceAngles,fixInitialSuspensionAngles=true,initialFrontLeftLowerArmAngle=pInitialization.frontLeftLowerArmAngle,initialFrontRightLowerArmAngle=pInitialization.frontRightLowerArmAngle,initialRearLeftLowerArmAngle=pInitialization.rearLeftLowerArmAngle,initialRearRightLowerArmAngle=pInitialization.rearRightLowerArmAngle)",
                "pInitialization(" + ",".join(pose) + ")",
                "driveline(" + ",".join(drive) + ")",
                "redeclare LoadedDriver driver(targetVel=initialVel,steadyStateTarget=if enableSteadyStateSequence then steadyStateTargets[steadyStatePointIndex] else driver.targetAy,steadyStatePreviousTarget=if enableSteadyStateSequence then steadyStatePreviousTarget else 0,steadyStateTargetStart=if enableSteadyStateSequence then steadyStatePointStart else driver.steerStart,driveTorqueCapacity=pVehicle.controller.tau_max*pVehicle.controller.finalDriveRatio,brakeTorqueCapacity=pVehicle.controller.mechanicalBrakeTorqueLimit)",
                "motor(motor(initialTorque="
                + v("motor.motor.tau_act")
                + "),rotor(phi(start="
                + v("motor.rotor.phi")
                + ")))",
                "steadyStatePointIndex(start=2)",
                "steadyStatePreviousTarget(start=4)",
                "steadyStatePointStart(start=7.8)",
            ]
        )
        + ");\nend LoadedCornerVehicle;\n"
    )
    return model


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source_mat", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.write_text(fixture(read_snapshot(args.source_mat, 11.95)))
