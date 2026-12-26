"""Check YMD Jacobians, zero-torque equivalence and local held/released dynamics."""

from __future__ import annotations

import tool_paths  # noqa: F401

# isort: split
import argparse
import json
import time
from pathlib import Path

import numpy as np
from native_ggv_boundary import correct
from native_trim import GAUGES, NativeTrim, solve_with_modes
from native_ymd import SideslipTrim, YawMomentEquations, load, solve_point
from validate_native_operating_point import transient


def yaw_acceleration(x, dx):
    a, b = x[2:4]
    ad, bd, cd = x[5:8]
    return float(
        np.sin(a) * dx[6]
        + np.cos(a) * np.cos(b) * dx[7]
        + np.cos(a) * ad * bd
        - np.sin(a) * np.cos(b) * ad * cd
        - np.cos(a) * np.sin(b) * bd * cd
    )


def yaw_rate(x):
    return np.sin(x[2]) * x[6] + np.cos(x[2]) * np.cos(x[3]) * x[7]


def released_step(system, x, dx, z, u, step):
    def fun(y):
        return system.residual(step, y[:49], (y[:49] - x) / step, y[49:], u)

    def jac(y):
        return system.jacobian(
            step, y[:49], (y[:49] - x) / step, y[49:], u, derivative_factor=1 / step
        )

    y = np.r_[x + step * dx, z]
    for _mode_attempt in range(6):
        y, iterations = correct(fun, jac, y, tolerance=1e-6, reuse=2)
        residual = float(max(abs(fun(y))))
        before = system.mode_signature()
        reset = system.update_mode(step, y[:49], (y[:49] - x) / step, y[49:], u)
        post = float(max(abs(fun(y))))
        reset_error = float(max(abs(reset - y[:49])))
        if post < 1e-6 and reset_error == 0:
            break
        if reset_error:
            raise RuntimeError(
                "Release step requires event-localizing integration after state reset"
            )
    else:
        raise RuntimeError("Release-step mode did not stabilize")
    return dict(
        step=step,
        residual_max=residual,
        post_event_residual_max=post,
        state_reset_max=reset_error,
        guard_changed=before != system.mode_signature(),
        yaw_rate_change_per_second=float((yaw_rate(y[:49]) - yaw_rate(x)) / step),
        iterations=iterations,
        mode_attempts=_mode_attempt + 1,
    )


def validation_accepted(report):
    zero = report["zero_torque_comparison"]
    return bool(
        zero["ggv_accepted"]
        and zero["ymd_accepted"]
        and abs(zero["holding_torque_Nm"]) < 1e-5
        and abs(zero["ay_difference"]) < 1e-6
        and zero["state_difference"] < 1e-6
        and all(
            c["point"]["accepted"]
            and c["jacobian_direction_relative_error"] < 1e-4
            and c["held_transient"]["accepted"]
            and abs(c["held_yaw_acceleration"]) < 1e-6
            and c["torque_release_sign_consistent"]
            and c["released_residual_max"] < 1e-6
            and all(
                s["post_event_residual_max"] < 1e-6
                and s["state_reset_max"] == 0
                and s["yaw_rate_change_per_second"] * c["point"]["yaw_moment_Nm"] > 0
                for s in c["released_steps"]
            )
            for c in report["checks"]
        )
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("package", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--grid", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    started = time.perf_counter()
    speed = (
        json.loads((args.grid / "report.json").read_text()).get("speed", 15) if args.grid else 15
    )
    system = load(args.package, speed)
    base = NativeTrim(system, args.package, speed)
    base, zero, zero_row = solve_with_modes(base, base.seed(), 0, 0, args.package)
    locked_checkpoint = system.frozen_checkpoint()
    base, seed, ggv = solve_with_modes(base, zero, 0, 4, args.package)
    beta = system.read(["sideslip"])["sideslip"]
    point, row, trim = solve_point(
        system, args.package, speed, beta, seed[-2], np.r_[seed, 0.0], base.reference
    )
    origin = dict(
        ggv_accepted=ggv["accepted"],
        ymd_accepted=row["accepted"],
        holding_torque_Nm=row["holding_torque_Nm"],
        ay_difference=row["ay"] - 4,
        state_difference=float(max(abs(point[:49] - seed[:49]))),
    )
    checks = []
    mode_seeds = {True: locked_checkpoint, False: system.frozen_checkpoint()}
    if bool(system.read(["driveline.differential.locked"])["driveline.differential.locked"]):
        raise RuntimeError("Validation requires a sliding-mode seed from the 4 m/s² trim")
    grid_rows = json.loads((args.grid / "report.json").read_text())["cases"] if args.grid else []
    cases = [(0, 10), (1, 10), (-1, -10)] + ([(2, 15), (4, -30), (-4, 30)] if args.grid else [])
    for beta_deg, steering_deg in cases:
        if args.grid:
            saved = np.load(args.grid / f"b{beta_deg}_d{steering_deg}.npz")
            grid_row = next(
                r
                for r in grid_rows
                if abs(r["beta_deg"] - beta_deg) < 1e-8
                and abs(r["steering_deg"] - steering_deg) < 1e-8
            )
            system.restore_frozen(mode_seeds[grid_row["locked"]])
            system.torque = saved["point"][-1]
            control = saved["point"][-4:]
            u = np.array([max(control[0], 0), max(-control[0], 0), control[1]])
            system.residual(0, saved["x"], saved["xdot"], saved["z"], u)
            trim = SideslipTrim(system, args.package, speed, np.deg2rad(beta_deg))
            point = np.r_[saved["x"], saved["z"], saved["xdot"][trim.free], control]
        point, row, trim = solve_point(
            system,
            args.package,
            speed,
            np.deg2rad(beta_deg),
            np.deg2rad(steering_deg),
            point,
            base.reference,
        )
        equations = YawMomentEquations(trim, np.deg2rad(steering_deg))
        equations.fun(point)
        jac = equations.jac(point)
        direction = np.random.default_rng(42).normal(size=len(point))
        # Fixed gauges (notably SOC at its clamp) are not feasible trim perturbations.
        direction[GAUGES] = 0
        if trim.locked:
            direction[41] = 0
        directional_checks = []
        for h in [1e-6, 1e-7, 1e-8]:
            fd = (equations.fun(point + h * direction) - equations.fun(point - h * direction)) / (
                2 * h
            )
            directional_checks.append(
                dict(
                    step=h,
                    relative_error=float(
                        np.linalg.norm(fd - jac @ direction) / max(1, np.linalg.norm(fd))
                    ),
                )
            )
        derivative_error = directional_checks[-1]["relative_error"]
        equations.fun(point)
        checkpoint = system.frozen_checkpoint()
        x, dx, z, u, _ = trim.unpack(point[:-1])
        consistent = system.solve_consistent(x=x, xdot=dx, z=z, inputs=u)
        held_acc = yaw_acceleration(x, consistent["xdot"])
        trim.ay = row["ay"]
        held = transient(trim, point[:-1], duration=0.01, step=0.001)
        system.restore_frozen(checkpoint)
        system.torque = 0
        system.residual(0, x, dx, z, u)
        released = system.solve_consistent(x=x, xdot=dx, z=z, inputs=u)
        release_acc = yaw_acceleration(x, released["xdot"])
        release_checkpoint = system.frozen_checkpoint()
        release_steps = []
        for step in [0.001, 0.0005]:
            system.restore_frozen(release_checkpoint)
            system.residual(0, x, released["xdot"], released["z"], u)
            release_steps.append(released_step(system, x, released["xdot"], released["z"], u, step))
        checks.append(
            dict(
                point=row,
                jacobian_direction_relative_error=derivative_error,
                jacobian_step_checks=directional_checks,
                held_yaw_acceleration=held_acc,
                released_yaw_acceleration=release_acc,
                released_residual_max=released["residual_max"],
                released_steps=release_steps,
                held_transient=held,
                torque_release_sign_consistent=bool(release_acc * row["yaw_moment_Nm"] > 0),
            )
        )
        system.restore_frozen(checkpoint)
        equations.fun(point)
    report = dict(
        wall_s=time.perf_counter() - started, zero_torque_comparison=origin, checks=checks
    )
    report["accepted"] = validation_accepted(report)
    (args.output / "report.json").write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))
    if not report["accepted"]:
        raise RuntimeError("YMD local validation rejected one or more checks")


if __name__ == "__main__":
    main()
