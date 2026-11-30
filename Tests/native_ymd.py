"""Restrained-yaw operating points from the full exported MBD DAE.

A world-Z torque holds constant curvature at fixed speed, sideslip and steering.
Its opposite is the yaw moment demand. No Izz*yaw-acceleration approximation.
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import sys
import time
from pathlib import Path

import numpy as np
from benchmark_native_operating_points import NativeTrim
from native_ggv_boundary import correct
from scipy.sparse import bmat, csc_matrix, diags
from scipy.sparse.linalg import splu


class HoldingTorqueSystem:
    """Expose the original three driver inputs to existing trim machinery."""

    input_names = ("acceleratorPedalCommand", "brakePedalCommand", "steeringAngleCommand")

    def __init__(self, native):
        if set(native.input_names) != set(self.input_names) | {"yawHoldingTorque"}:
            raise ValueError("Requires the dedicated four-input yaw-moment export")
        self.native = native
        self.torque = 0.0

    def __getattr__(self, name):
        return getattr(self.native, name)

    def inputs(self, u):
        values = dict(zip(self.input_names, u, strict=True), yawHoldingTorque=self.torque)
        return np.array([values[n] for n in self.native.input_names])

    def residual(self, t, x, dx, z, inputs=None):
        return self.native.residual(t, x, dx, z, self.inputs(inputs))

    def algebraic_jacobian(self, t, x, dx, z, inputs=None):
        return self.native.algebraic_jacobian(t, x, dx, z, self.inputs(inputs))

    def jacobian(self, t, x, dx, z, inputs=None, **kwargs):
        return self.native.jacobian(t, x, dx, z, self.inputs(inputs), **kwargs)

    def update_mode(self, t, x, dx, z, inputs=None):
        return self.native.update_mode(t, x, dx, z, self.inputs(inputs))

    def solve_consistent(self, *, inputs, **kwargs):
        return self.native.solve_consistent(inputs=self.inputs(inputs), **kwargs)


class SideslipTrim(NativeTrim):
    def __init__(self, system, package, speed, beta):
        super().__init__(system, package, speed)
        self.beta = beta
        self.shaft_columns = sorted(set(self.shaft_columns) | self.zdependencies("sideslip", set()))

    def _residual_from_unpacked(self, y, unpacked, *, trial=False):
        r = super()._residual_from_unpacked(y, unpacked, trial=trial)
        # Replace prescribed lateral acceleration with prescribed sideslip.
        r[-2] = self.s.read(["sideslip"])["sideslip"] - self.beta
        return r


class YawMomentEquations:
    def __init__(self, trim, steering):
        self.trim, self.steering = trim, steering

    def fun(self, point):
        self.trim.s.torque = point[-1]
        return np.r_[self.trim.residual(point[:-1]), point[-3] - self.steering]

    def jac(self, point):
        residual = self.fun(point)
        base = self.trim.jacobian(point[:-1], residual[:-1])
        shifted = point.copy()
        shifted[-1] += 0.01
        torque_column = (self.fun(shifted)[:-1] - residual[:-1]) / 0.01
        self.fun(point)
        steering = np.zeros(self.trim.size)
        steering[-2] = 1
        return bmat(
            [
                [base, csc_matrix(torque_column[:, None])],
                [csc_matrix(steering[None, :]), csc_matrix((1, 1))],
            ],
            format="csc",
        )


def cached_correct(system, equations, initial):
    """Residual-checked chord steps; refresh a stale matrix before failing."""
    key = (len(initial), system.mode_signature())
    cache = system.ymd_jacobian_cache
    stats = system.ymd_cache_stats
    factor, weights = cache.get(key, (None, None))
    age = 1 if factor is not None else 0
    stats["cache_hits"] += int(factor is not None)
    y = initial.copy()
    for iteration in range(35):
        f = equations.fun(y)
        if getattr(system, "ymd_progress", None):
            system.ymd_progress(float(np.max(abs(f))))
        if np.max(abs(f)) < 1e-6:
            if factor is not None:
                cache[key] = (factor, weights)
                if len(cache) > 8:
                    del cache[next(iter(cache))]
            return y, iteration
        if factor is None:
            matrix = equations.jac(y)
            weights = 1 / np.maximum(1.0, abs(matrix).max(axis=1).toarray().ravel())
            factor = splu((diags(weights) @ matrix).tocsc())
            stats["jacobian_builds"] += 1
            age = 0
        step = factor.solve(-weights * f)
        merit = np.linalg.norm(weights * f)
        for alpha in (1.0, 0.5, 0.25, 0.125, 0.0625, 0.03125, 0.015625):
            candidate = y + alpha * step
            trial = equations.fun(candidate)
            trial_merit = np.linalg.norm(weights * trial)
            if np.max(abs(trial)) < 1e-6 or trial_merit < merit:
                y = candidate
                age += 1
                if trial_merit > 0.8 * merit or alpha < 1 or age >= 8:
                    factor = None
                break
        else:
            if age:
                factor = None
                stats["stale_matrix_fallbacks"] += 1
                continue
            raise RuntimeError("YMD Newton line search failed with a fresh Jacobian")
    raise RuntimeError("YMD Newton iteration limit")


def solve_point(system, package, speed, beta, steering, seed, reference):
    started = time.perf_counter()
    point = seed.copy()
    for _attempt in range(6):
        trim = SideslipTrim(system, package, speed, beta)
        trim.reference = reference.copy()
        equations = YawMomentEquations(trim, steering)
        if getattr(system, "use_ymd_jacobian_cache", False):
            point, iterations = cached_correct(system, equations, point)
        else:
            point, iterations = correct(
                equations.fun, equations.jac, point, maxiter=35, tolerance=1e-6, reuse=4
            )
        x, dx, z, u, _ = trim.unpack(point[:-1])
        before = system.mode_signature()
        reset = system.update_mode(0, x, dx, z, u)
        error = float(max(abs(equations.fun(point))))
        if before == system.mode_signature() and np.array_equal(reset, x) and error < 1e-6:
            break
        next_trim = SideslipTrim(system, package, speed, beta)
        point = np.r_[reset, z, dx[next_trim.free], point[-4:]]
    else:
        raise RuntimeError("Yaw-moment discrete mode did not stabilize")
    out = system.read(trim.output_names + ["sideslip", "roll"])
    cap, torque, slip = (out["driveline.differential." + n] for n in ["capacity", "T_lock", "dw"])
    mode_valid = (
        (abs(torque) <= cap + 1e-5 and abs(slip) < 1e-6)
        if trim.locked
        else (torque * slip <= 1e-8 and abs(abs(torque) - trim.friction_ratio * cap) < 1e-4)
    )
    physical = bool(
        mode_valid
        and abs(point[-4]) <= 1 + 1e-7
        and abs(steering) <= np.deg2rad(120)
        and min(out["Fz_" + w] for w in ["FL", "FR", "RL", "RR"]) > 0
        and min(x[i] for i in [17, 23, 29, 35]) >= -1e-6
        and abs(out["motor.motor.rpm"]) <= trim.max_rpm + 1e-3
    )
    row = dict(
        beta_deg=float(np.degrees(beta)),
        steering_deg=float(np.degrees(steering)),
        speed=speed,
        ay=float(point[-2] * speed),
        yaw_moment_Nm=float(-point[-1]),
        holding_torque_Nm=float(point[-1]),
        pedal=float(point[-4]),
        yaw_rate=float(point[-2]),
        residual_max=error,
        accepted=physical,
        mode_valid=bool(mode_valid),
        locked=trim.locked,
        mode_attempts=_attempt + 1,
        iterations=iterations,
        wall_s=time.perf_counter() - started,
        outputs=out,
    )
    return point, row, trim


def load(package, speed=15):
    spec = importlib.util.spec_from_file_location("ymd_runtime", package / "_runtime.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return HoldingTorqueSystem(module.System(package, overrides={"initialVel": speed}))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("package", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--pilot", action="store_true")
    parser.add_argument("--speed", type=float, default=15)
    parser.add_argument("--jacobian-cache", action="store_true")
    parser.add_argument("--capture-signals", type=Path)
    args = parser.parse_args()
    if not np.isfinite(args.speed) or args.speed <= 0:
        parser.error("speed must be finite and positive")
    args.output.mkdir(parents=True, exist_ok=True)
    started = time.perf_counter()
    system = load(args.package, args.speed)
    system.use_ymd_jacobian_cache = args.jacobian_cache
    system.ymd_jacobian_cache = {}
    system.ymd_cache_stats = dict(cache_hits=0, jacobian_builds=0, stale_matrix_fallbacks=0)
    capture_names = json.loads(args.capture_signals.read_text()) if args.capture_signals else []
    progress_point = [0, 0]
    initial_residual = [None]

    def progress(residual):
        if not np.isfinite(residual):
            return
        if initial_residual[0] is None:
            initial_residual[0] = max(residual, 1e-5)
        denominator = np.log10(initial_residual[0] / 1e-6)
        percent = float(
            np.clip(95 * np.log10(initial_residual[0] / max(residual, 1e-6)) / denominator, 0, 95)
        )
        print(
            json.dumps(
                dict(
                    event="progress",
                    beta_deg=progress_point[0],
                    steering_deg=progress_point[1],
                    percent=percent,
                    residual_max=residual,
                )
            ),
            flush=True,
        )

    def capture(point, trim, row):
        if not args.capture_signals:
            return
        x, dx, z, u, _ = trim.unpack(point[:-1])
        system.residual(0, x, dx, z, u)
        payload = dict(
            row=row,
            state=dict(zip(system.state_names, x.tolist(), strict=True)),
            derivatives=dict(zip(system.state_names, dx.tolist(), strict=True)),
            algebraic=dict(zip(system.algebraic_names, z.tolist(), strict=True)),
            inputs=dict(zip(system.native.input_names, system.inputs(u).tolist(), strict=True)),
            signals=system.read(capture_names),
            mode_signature=system.mode_signature(),
        )
        target = args.output / f"b{progress_point[0]:g}_d{progress_point[1]:g}.json"
        temporary = target.with_suffix(".tmp")
        temporary.write_text(json.dumps(payload, allow_nan=False))
        temporary.replace(target)
        print(
            json.dumps(
                dict(
                    event="point",
                    beta_deg=progress_point[0],
                    steering_deg=progress_point[1],
                    accepted=True,
                    percent=100,
                )
            ),
            flush=True,
        )

    if args.capture_signals:
        system.ymd_progress = progress
    base = NativeTrim(system, args.package, args.speed)
    seed = np.r_[base.seed(), 0.0]
    reference = base.reference.copy()
    candidates = (
        [(0, 0), (0, 10), (1, 10), (-1, -10), (2, 20), (-2, -20), (4, 40)]
        if args.pilot
        else [(b, d) for b in range(-4, 5) for d in range(-30, 31, 5)]
    )
    # Start near the origin and continue from the closest accepted point/mode.
    candidates.sort(key=lambda p: abs(p[0]) + abs(p[1]) / 10)
    accepted = [(0.0, 0.0, seed, system.frozen_checkpoint(), base.unpack(seed[:-1])[:4])]
    rows = []
    locked_checkpoint = None
    factor_seeds = {}
    for beta, steering in candidates:
        progress_point[:] = [beta, steering]
        initial_residual[0] = None
        nearest = min(
            reversed(accepted), key=lambda p: abs(p[0] - beta) + abs(p[1] - steering) / 10
        )
        system.ymd_jacobian_cache.update(factor_seeds.get(id(nearest[2]), {}))
        system.restore_frozen(nearest[3])
        system.torque = nearest[2][-1]
        system.residual(0, *nearest[4])
        tick = time.perf_counter()
        try:
            point, row, trim = solve_point(
                system,
                args.package,
                args.speed,
                np.deg2rad(beta),
                np.deg2rad(steering),
                nearest[2],
                reference,
            )
            if row["accepted"]:
                key = (len(point), system.mode_signature())
                factor_seeds[id(point)] = (
                    {key: system.ymd_jacobian_cache[key]}
                    if key in system.ymd_jacobian_cache
                    else {}
                )
                accepted.append(
                    (beta, steering, point, system.frozen_checkpoint(), trim.unpack(point[:-1])[:4])
                )
                x, dx, z, u, _ = trim.unpack(point[:-1])
                np.savez(
                    args.output / f"b{beta}_d{steering}.npz",
                    point=point,
                    x=x,
                    xdot=dx,
                    z=z,
                    inputs=system.inputs(u),
                )
        except (RuntimeError, ValueError) as exc:
            row = dict(
                beta_deg=beta,
                steering_deg=steering,
                accepted=False,
                error=str(exc),
                wall_s=time.perf_counter() - tick,
            )
        if row["accepted"] and beta == 0 and steering == 0 and row["locked"]:
            locked_checkpoint = system.frozen_checkpoint()
        if not row["accepted"] and locked_checkpoint is not None:
            original = row
            system.restore_frozen(locked_checkpoint)
            x, dx, z, u = [v.copy() for v in nearest[4]]
            system.torque = nearest[2][-1]
            x[41] = 0
            system.residual(0, x, dx, z, u)
            locked_trim = SideslipTrim(system, args.package, args.speed, np.deg2rad(beta))
            locked_seed = np.r_[x, z, dx[locked_trim.free], nearest[2][-4:]]
            tick = time.perf_counter()
            try:
                point, row, trim = solve_point(
                    system,
                    args.package,
                    args.speed,
                    np.deg2rad(beta),
                    np.deg2rad(steering),
                    locked_seed,
                    reference,
                )
                row["first_attempt"] = original
                row["locked_branch_attempted"] = True
                if row["accepted"]:
                    key = (len(point), system.mode_signature())
                    factor_seeds[id(point)] = (
                        {key: system.ymd_jacobian_cache[key]}
                        if key in system.ymd_jacobian_cache
                        else {}
                    )
                    accepted.append(
                        (
                            beta,
                            steering,
                            point,
                            system.frozen_checkpoint(),
                            trim.unpack(point[:-1])[:4],
                        )
                    )
                    x, dx, z, u, _ = trim.unpack(point[:-1])
                    np.savez(
                        args.output / f"b{beta:g}_d{steering:g}.npz",
                        point=point,
                        x=x,
                        xdot=dx,
                        z=z,
                        inputs=system.inputs(u),
                    )
            except (RuntimeError, ValueError) as exc:
                row = dict(
                    original,
                    locked_branch_attempt=dict(error=str(exc), wall_s=time.perf_counter() - tick),
                )
        if row["accepted"]:
            capture(point, trim, row)
        rows.append(row)
        print(json.dumps({k: v for k, v in row.items() if k != "outputs"}), flush=True)
        (args.output / "report.json").write_text(
            json.dumps(
                dict(
                    wall_s=time.perf_counter() - started,
                    speed=args.speed,
                    cache_stats=system.ymd_cache_stats,
                    cases=rows,
                    export=system.metadata,
                ),
                indent=2,
            )
        )

    initial_wall = time.perf_counter() - started
    for index, original in enumerate(rows):
        if original["accepted"]:
            continue
        beta, steering = original["beta_deg"], original["steering_deg"]
        progress_point[:] = [beta, steering]
        initial_residual[0] = None
        attempts = [original]
        neighbors = sorted(accepted, key=lambda p: abs(p[0] - beta) + abs(p[1] - steering) / 10)[:8]
        for neighbor in neighbors:
            system.ymd_jacobian_cache.update(factor_seeds.get(id(neighbor[2]), {}))
            system.restore_frozen(neighbor[3])
            system.torque = neighbor[2][-1]
            system.residual(0, *neighbor[4])
            tick = time.perf_counter()
            try:
                point, row, trim = solve_point(
                    system,
                    args.package,
                    args.speed,
                    np.deg2rad(beta),
                    np.deg2rad(steering),
                    neighbor[2],
                    reference,
                )
                attempts.append(row)
                if row["accepted"]:
                    key = (len(point), system.mode_signature())
                    factor_seeds[id(point)] = (
                        {key: system.ymd_jacobian_cache[key]}
                        if key in system.ymd_jacobian_cache
                        else {}
                    )
                    accepted.append(
                        (
                            beta,
                            steering,
                            point,
                            system.frozen_checkpoint(),
                            trim.unpack(point[:-1])[:4],
                        )
                    )
                    x, dx, z, u, _ = trim.unpack(point[:-1])
                    np.savez(
                        args.output / f"b{beta:g}_d{steering:g}.npz",
                        point=point,
                        x=x,
                        xdot=dx,
                        z=z,
                        inputs=system.inputs(u),
                    )
                    capture(point, trim, row)
                    rows[index] = dict(row, recovery_attempts=attempts)
                    break
            except (RuntimeError, ValueError) as exc:
                attempts.append(
                    dict(error=str(exc), wall_s=time.perf_counter() - tick, accepted=False)
                )
        else:
            rows[index] = dict(original, recovery_attempts=attempts)
        print("RECOVERY", beta, steering, rows[index]["accepted"], len(attempts), flush=True)
        (args.output / "report.json").write_text(
            json.dumps(
                dict(
                    wall_s=time.perf_counter() - started,
                    speed=args.speed,
                    cache_stats=system.ymd_cache_stats,
                    initial_grid_wall_s=initial_wall,
                    cases=rows,
                    export=system.metadata,
                ),
                indent=2,
            )
        )

    return 0 if all(row["accepted"] for row in rows) else 1


if __name__ == "__main__":
    sys.exit(main())
