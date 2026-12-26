"""Check direct assembled chassis acceleration and steering-reaction elimination.

This retains the original mass and force equations. It is restricted to the
frozen scalar-rotor vehicle, with other subsystem unknowns held by the caller.
"""

import argparse
import hashlib
import importlib.util
import json
from pathlib import Path

import numpy as np

BODIES = (1, 4, 8, 12, 16)
ACCELERATIONS = ["accX", "accY", "chassis.bodyAcceleration[3]"] + [
    f"chassis.core.acceleration[{i}]" for i in range(4, 12)
]
TARGETS = (
    ACCELERATIONS
    + [f"chassis.core.externalLoad[{i}]" for i in (4, 7, 8, 9, 10, 11, 12)]
    + ["chassis.core.moment[1,1]", "chassis.core.rackForce", "handwheelTorque"]
)


def condense(system, z):
    mass = np.array(
        list(
            system.read(
                [f"chassis.core.massMatrix[{i},{j}]" for i in range(1, 13) for j in range(1, 13)]
            ).values()
        )
    ).reshape(12, 12)
    bias = np.array(list(system.read([f"chassis.core.bias[{i}]" for i in range(1, 13)]).values()))
    force = np.array(
        list(
            system.read(
                [f"chassis.core.force[{b},{i}]" for b in BODIES for i in range(1, 4)]
            ).values()
        )
    ).reshape(5, 3)
    moment = np.array(
        list(
            system.read(
                [f"chassis.core.moment[{b},{i}]" for b in BODIES for i in range(1, 4)]
            ).values()
        )
    ).reshape(5, 3)
    position = np.array(
        list(
            system.read(
                [f"chassis.core.data.position[{b},{i}]" for b in BODIES for i in range(1, 4)]
            ).values()
        )
    ).reshape(5, 3)
    linear = np.array(
        list(
            system.read(
                [
                    f"chassis.core.data.linearJacobian[{b},{i},{j}]"
                    for b in BODIES
                    for i in range(1, 4)
                    for j in range(1, 7)
                ]
            ).values()
        )
    ).reshape(5, 3, 6)
    angular = np.array(
        list(
            system.read(
                [
                    f"chassis.core.data.angularJacobian[{b},{i},{j}]"
                    for b in BODIES
                    for i in range(1, 4)
                    for j in range(1, 7)
                ]
            ).values()
        )
    ).reshape(5, 3, 6)
    gear, rack_acceleration, mount = system.read(
        ["chassis.steeringGear.ratio", "chassis.core.rackAcceleration", "chassis.chassisFrame.t[1]"]
    ).values()
    if abs(gear) < 1e-12 or np.max(abs(angular[0, 0])) > 1e-12:
        raise ValueError("Unsupported steering reaction projection")
    moment[0, 0] = mount
    external = np.concatenate(
        (
            force.sum(axis=0),
            (np.cross(position, force) + moment).sum(axis=0),
            np.einsum("bij,bi->j", linear, force) + np.einsum("bij,bi->j", angular, moment),
        )
    )
    generalized = np.concatenate(
        (
            np.zeros(6),
            np.array(
                list(
                    system.read(
                        [f"chassis.core.generalizedForce[{i}]" for i in range(1, 6)]
                    ).values()
                )
            ),
        )
    )
    rhs = generalized + external[:11] - bias[:11] - mass[:11, 11] * rack_acceleration
    effective = mass[:11, :11].copy()
    effective[3] -= mass[11, :11] / gear
    rhs[3] += (mass[11, 11] * rack_acceleration + bias[11] - external[11]) / gear
    acceleration = np.linalg.solve(effective, rhs)
    rack_force = (
        mass[11, :11] @ acceleration + mass[11, 11] * rack_acceleration + bias[11] - external[11]
    )
    handwheel = -rack_force / gear
    external[3] += rack_force / gear
    assignments = dict(zip(ACCELERATIONS, map(float, acceleration), strict=False))
    assignments.update(
        {
            f"chassis.core.externalLoad[{i}]": float(external[i - 1])
            for i in (4, 7, 8, 9, 10, 11, 12)
        }
    )
    assignments.update(
        {
            "chassis.core.moment[1,1]": float(mount - handwheel),
            "chassis.core.rackForce": float(rack_force),
            "handwheelTorque": float(handwheel),
        }
    )
    projected = z.copy()
    for name, value in assignments.items():
        projected[list(system.algebraic_names).index(name)] = value
    return projected, assignments


def check(package, trajectory, output):
    spec = importlib.util.spec_from_file_location("chassis_runtime", package / "_runtime.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    replay = json.loads(trajectory.with_name("report.json").read_text())
    system = module.System(package.resolve(), overrides=replay["overrides"])
    values = np.load(trajectory)["values"]
    derivatives = np.gradient(values[:, 1 : system.nx + 1], values[:, 0], axis=0)
    rng = np.random.default_rng(6103)
    maximum = 0.0
    samples = 0
    worst = None
    for index in np.linspace(0, len(values) - 1, 31, dtype=int):
        t = values[index, 0]
        original = values[index, 1 : system.nx + 1]
        original_z = values[index, system.nx + 1 :]
        u = np.array([replay["commands"][n] for n in system.input_names]) * np.clip(
            (t - 0.01) / 0.01, 0, 1
        )
        for perturb in (False, True):
            x = original.copy()
            dx = derivatives[index].copy()
            z = original_z.copy()
            if perturb:
                x += rng.normal(size=len(x)) * 1e-6
                dx += rng.normal(size=len(dx)) * 0.01
                for name in TARGETS:
                    z[list(system.algebraic_names).index(name)] += rng.normal() * 0.1
            system.update_mode(t, x, dx, z, u)
            system.residual(t, x, dx, z, u)
            projected, assignments = condense(system, z)
            residual = system.residual(t, x, dx, projected, u)
            error = float(np.max(abs(residual[89:110])))
            samples += 1
            if error > maximum:
                maximum = error
                worst = dict(
                    time=float(t), perturbed=perturb, row=int(89 + np.argmax(abs(residual[89:110])))
                )
    result = dict(
        scope=__doc__,
        samples=samples,
        maximum_residual=maximum,
        worst=worst,
        passed=maximum < 1e-6,
        targets=TARGETS,
        rows=list(range(89, 110)),
        full_vehicle_qualified=False,
        package_sha256=hashlib.sha256((package / "system.json").read_bytes()).hexdigest(),
        trajectory_sha256=hashlib.sha256(trajectory.read_bytes()).hexdigest(),
    )
    output.mkdir(exist_ok=False, parents=True)
    (output / "report.json").write_text(json.dumps(result, indent=2) + "\n")
    (output / Path(__file__).name).write_bytes(Path(__file__).read_bytes())
    print(json.dumps(result, indent=2))
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("package", "trajectory", "output"):
        parser.add_argument(name, type=Path)
    result = check(**vars(parser.parse_args()))
    raise SystemExit(0 if result["passed"] else 1)
