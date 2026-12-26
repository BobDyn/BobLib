"""Short fixed-mode backward-Euler check of a native DAE operating point.

Rejects mode changes; this is a local consistency check, not an event-localizing
integrator, stability proof, or validation against measured vehicle behavior.
"""

from __future__ import annotations

import tool_paths  # noqa: F401

# isort: split
import argparse
import importlib.util
import json
import time
from pathlib import Path

import numpy as np
from benchmark_python_ggv import path_accelerations
from native_trim import NativeTrim, solve_with_modes
from scipy.sparse import diags
from scipy.sparse.linalg import splu


def transient(trim, point, *, duration=0.02, step=0.002, package=None, compare_evolving=False):
    if not np.isfinite([duration, step]).all() or duration <= 0 or step <= 0:
        raise ValueError('Duration and timestep must be finite and positive')
    if round(duration / step) < 1 or not np.isclose(round(duration / step) * step, duration):
        raise ValueError('Duration must contain an integer number of timesteps')
    system = trim.s
    x, dx, z, inputs, _ = trim.unpack(point)
    x, z = x.copy(), z.copy()
    target = np.array([trim.ax, trim.ay])
    initial = path_accelerations(x, dx)
    started = time.perf_counter()
    history = []
    for k in range(round(duration / step)):
        t = (k + 1) * step
        previous = x.copy()
        y = np.r_[x + step * dx, z]
        for _ in range(12):
            x, z = y[: system.nx], y[system.nx :]
            dx = (x - previous) / step
            r = system.residual(t, x, dx, z, inputs)
            if max(abs(r)) < 1e-6:
                break
            jac = system.jacobian(t, x, dx, z, inputs, derivative_factor=1 / step)
            scale = 1 / np.maximum(1, abs(jac).max(axis=1).toarray().ravel())
            delta = splu((diags(scale) @ jac).tocsc()).solve(-scale * r)
            merit = np.linalg.norm(scale * r)
            for alpha in (1, 0.5, 0.25, 0.125, 0.0625):
                trial = y + alpha * delta
                rr = system.residual(
                    t,
                    trial[: system.nx],
                    (trial[: system.nx] - previous) / step,
                    trial[system.nx :],
                    inputs,
                )
                if max(abs(rr)) < 1e-6 or np.linalg.norm(scale * rr) < merit:
                    y = trial
                    break
            else:
                raise RuntimeError(f"Transient Newton line search failed at t={t:g}, residual={max(abs(r)):.6g}")
        else:
            raise RuntimeError("Transient Newton iteration limit")
        before = system.mode_signature()
        mode_names = [
            n
            for n, v in system._variables.items()
            if v["classType"] in ("bAlg", "iAlg") and v.get("alias") == "noAlias"
        ]
        mode_values = system.read(mode_names)
        reset = system.update_mode(t, x, dx, z, inputs)
        guard_refresh = before != system.mode_signature()
        if before != system.mode_signature() or not np.array_equal(reset, x):
            after_values = system.read(mode_names)
            changes = {
                n: [v, after_values[n]] for n, v in mode_values.items() if v != after_values[n]
            }
            # Inactive guards (e.g. equality at a sliding-friction threshold)
            # can change without changing any mode or the residual equations.
            refreshed = system.residual(t, x, dx, z, inputs)
            if changes or not np.array_equal(reset, x) or max(abs(refreshed)) >= 1e-6:
                raise RuntimeError(
                    f"Discrete event at t={t}; changes={changes}; fixed-mode validation stops"
                )
        out = system.read(["Fz_FL", "Fz_FR", "Fz_RL", "Fz_RR", "motor.motor.rpm"])
        history.append(
            dict(
                time=t,
                acceleration=path_accelerations(x, dx).tolist(),
                inactive_guard_refresh=guard_refresh,
                min_load=min(out[n] for n in ("Fz_FL", "Fz_FR", "Fz_RL", "Fz_RR")),
                motor_rpm=out["motor.motor.rpm"],
                residual_max=float(max(abs(r))),
            )
        )
    final = path_accelerations(x, dx)
    tolerance = 0.05 * max(1, float(np.linalg.norm(target)))
    acceleration_consistent = max(np.linalg.norm(np.array(h['acceleration'])-target)
                                  for h in history) <= tolerance
    load_bounds_respected = min(h['min_load'] for h in history) > 0
    rpm_bounds_respected = max(abs(h['motor_rpm']) for h in history) <= trim.max_rpm+1e-3
    evolving = None
    operating_point_consistent = acceleration_consistent
    if compare_evolving and not acceleration_consistent:
        from native_fixed_controls import fixed_controls
        checkpoint = system.frozen_checkpoint()
        try:
            steady = fixed_controls(system,package,x,dx,z,inputs)
            error = float(np.linalg.norm(final-[steady['ax'],steady['ay']]))
            threshold = .05*max(1.,float(np.hypot(steady['ax'],steady['ay'])))
            evolving = dict(steady=steady,acceleration_error=error,tolerance=threshold,
                            accepted=bool(steady['accepted'] and error<=threshold))
            operating_point_consistent = evolving['accepted']
        except (RuntimeError,ValueError) as exc:
            evolving = dict(accepted=False,error=str(exc))
        finally:
            system.restore_frozen(checkpoint)
            system.residual(duration,x,dx,z,inputs)
    return dict(
        duration=duration,
        step=step,
        wall_s=time.perf_counter() - started,
        initial_acceleration=initial.tolist(),
        final_acceleration=final.tolist(),
        max_acceleration_error=float(
            max(np.linalg.norm(np.array(h["acceleration"]) - target) for h in history)
        ),
        acceleration_consistent=bool(acceleration_consistent),
        operating_point_consistent=bool(operating_point_consistent),
        evolving_operating_point=evolving,
        load_bounds_respected=bool(load_bounds_respected),
        rpm_bounds_respected=bool(rpm_bounds_respected),
        rpm_limit_exit_time=next((h['time'] for h in history if abs(h['motor_rpm'])>trim.max_rpm+1e-3),None),
        max_motor_rpm=float(max(abs(h['motor_rpm']) for h in history)),
        accepted=bool(operating_point_consistent and load_bounds_respected and rpm_bounds_respected),
        history=history,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("package", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--ax", type=float, default=0)
    parser.add_argument("--ay", type=float, default=0)
    parser.add_argument("--step", type=float, default=0.002)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    spec = importlib.util.spec_from_file_location(
        "native_dae_runtime", args.package / "_runtime.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    system = module.System(args.package, overrides={"initialVel": 15})
    trim = NativeTrim(system, args.package, 15)
    trim, point, solve = solve_with_modes(
        trim, trim.seed(braking=args.ax < 0), args.ax, args.ay, args.package
    )
    report = {"solve": solve}
    if solve["accepted"]:
        try:
            report["transient"] = transient(trim, point, step=args.step)
        except RuntimeError as exc:
            report["transient"] = {"accepted": False, "error": str(exc)}
    (args.output / "report.json").write_text(json.dumps(report, indent=2))
    print(json.dumps(report), flush=True)


if __name__ == "__main__":
    main()
