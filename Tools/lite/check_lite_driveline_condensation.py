"""Check exact ideal-axis mechanical condensation in the retained generated vehicle.

Gear loss and differential transfer torque remain outer unknowns in this check.
This preserves their source constitutive equations while testing the inertia and
gear relationships that can be removed from the outer linear solve.
"""

import argparse
import hashlib
import importlib.util
import json
from pathlib import Path

import numpy as np


def condense(system, x, dx, z):
    names = (
        "driveline.leftHalfshaft.rotor.J",
        "driveline.rightHalfshaft.rotor.J",
        "driveline.diffInputRotor.J",
        "motor.rotor.J",
        "driveline.finalDrive.ratio",
        "transmission.gear.gear.ratio",
        "driveline.leftHalfshaftTorque",
        "driveline.rightHalfshaftTorque",
        "motor.motor.tau_act",
        "transmission.gear.gear.tauLoss",
        "driveline.diffLockTorque",
        "driveline.leftHalfshaft.mount.t[2]",
        "driveline.rightHalfshaft.mount.t[2]",
    )
    jl, jr, jc, jm, gf, gt, left, right, motor, loss, lock, mount_left, mount_right = system.read(
        names
    ).values()
    if not (jl > 0 and jr > 0 and jc >= 0 and jm > 0 and gf > 0 and gt > 0):
        raise ValueError("Unsupported inertia or gearing")
    gear = gf * gt
    mass_sum = jl + jr
    mass_difference = jr - jl
    matrix = np.array(
        [
            [mass_sum + jc + jm * gear * gear, 0.5 * mass_difference],
            [mass_difference, 0.5 * mass_sum],
        ]
    )
    mean, relative = np.linalg.solve(
        matrix, [gear * (motor - loss) + left + right, right - left - 2 * lock]
    )
    motor_acceleration = gear * mean
    differential_input = mass_sum * mean + 0.5 * mass_difference * relative - left - right
    rotor_input = differential_input + jc * mean
    transmission_input = motor - jm * motor_acceleration
    transmission_output = -rotor_input / gf
    assignments = {
        "motor.rotor.a": motor_acceleration,
        "transmission.gear.gear.a_a": motor_acceleration,
        "der(der(transmission.gear.gear.phi_b))": gf * mean,
        "der(driveline.motorSideSpeed)": gf * mean,
        "der(der(driveline.finalDrive.phi_a))": gf * mean,
        "der(der(driveline.finalDrive.phi_b))": mean,
        "driveline.diffInputRotor.a": mean,
        "$cseb5710": 2 * mean,
        "driveline.leftHalfshaft.rotor.a": mean - relative / 2,
        "driveline.rightHalfshaft.rotor.a": mean + relative / 2,
        "driveline.differential.clutch.a_relfric": relative,
        "driveline.differential.T_in": differential_input,
        "driveline.differential.T_left_drive": differential_input / 2 + lock,
        "driveline.differential.T_right_drive": differential_input / 2 - lock,
        "driveline.differential.gearing.shaft_right.tau": -differential_input / 2,
        "driveline.diffInputRotor.flange_a.tau": rotor_input,
        "driveline.finalDrive.flange_a.tau": rotor_input / gf,
        "driveline.finalDrive.support.tau": rotor_input - rotor_input / gf,
        "motor.rotor.flange_b.tau": -transmission_input,
        "transmission.engineFlange.flange.tau": transmission_input,
        "transmission.gear.inputFlange.tau": transmission_input,
        "transmission.gear.outputFlange.tau": transmission_output,
        "transmission.transmissionMount.t[2]": -transmission_input - transmission_output,
        "driveline.chassisFrame.t[2]": rotor_input
        - rotor_input / gf
        + mount_left
        + mount_right
        - transmission_input
        - transmission_output,
    }
    projected = z.copy()
    for name, value in assignments.items():
        projected[list(system.algebraic_names).index(name)] = value
    rate = dx.copy()
    rate[list(system.state_names).index("motor.rotor.w")] = motor_acceleration
    rate[list(system.state_names).index("driveline.differential.clutch.w_rel")] = relative
    return rate, projected


def check(package, trajectory, output):
    spec = importlib.util.spec_from_file_location("driveline_runtime", package / "_runtime.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    replay = json.loads(trajectory.with_name("report.json").read_text())
    system = module.System(package.resolve(), overrides=replay["overrides"])
    values = np.load(trajectory)["values"]
    rates = np.gradient(values[:, 1 : 1 + system.nx], values[:, 0], axis=0)
    # Frozen export residuals for momentum, gear constraints and mount balance.
    rows = [
        46,
        49,
        50,
        51,
        52,
        53,
        54,
        57,
        58,
        59,
        60,
        61,
        62,
        63,
        64,
        65,
        66,
        67,
        77,
        78,
        79,
        80,
        81,
        82,
        83,
        84,
    ]
    rng = np.random.default_rng(87232)
    cases = []
    for index in range(0, len(values), max(1, len(values) // 50)):
        sample = values[index]
        t = float(sample[0])
        base = sample[1 : system.nx + 1].copy()
        dx = np.ascontiguousarray(rates[index])
        z = sample[system.nx + 1 :].copy()
        u = np.array([replay["commands"][n] for n in system.input_names]) * np.clip(
            (t - 0.01) / 0.01, 0, 1
        )
        for scale in (0.0, 1e-6, 1e-4):
            x = base + rng.normal(size=system.nx) * scale
            trial = z + rng.normal(size=system.nz) * scale
            system.residual(t, x, dx, trial, u)
            rate, projected = condense(system, x, dx, trial)
            residual = system.residual(t, x, rate, projected, u)
            error = float(np.max(abs(residual[rows])))
            cases.append(
                dict(
                    time=t,
                    perturbation=scale,
                    error=error,
                    passed=bool(np.isfinite(error) and error < 1e-8),
                )
            )
    report = dict(
        scope=__doc__,
        passed=all(c["passed"] for c in cases),
        cases=cases,
        residual_rows=rows,
        algebraics_condensed=24,
        derivatives_condensed=2,
        package_sha256=hashlib.sha256((package / "system.json").read_bytes()).hexdigest(),
        model_info_sha256=hashlib.sha256(
            (package / "_build/model_info.json").read_bytes()
        ).hexdigest(),
        trajectory_sha256=hashlib.sha256(trajectory.read_bytes()).hexdigest(),
        full_vehicle_integrated=False,
        realtime_qualified=False,
    )
    with output.open("x") as stream:
        json.dump(report, stream, indent=2)
    print(
        json.dumps(
            dict(
                passed=report["passed"],
                cases=len(cases),
                maximum_error=max(c["error"] for c in cases),
            )
        )
    )
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("package", "trajectory", "output"):
        parser.add_argument(name, type=Path)
    raise SystemExit(0 if check(**vars(parser.parse_args()))["passed"] else 1)
