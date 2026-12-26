"""Try a native locked-mode checkpoint at unresolved YMD grid points.

The held mode is only a candidate: native event iteration and the static torque
capacity check must still accept the solved root. No friction state is patched.
"""

from __future__ import annotations

import tool_paths  # noqa: F401

# isort: split
import argparse
import json
import time
from pathlib import Path

import numpy as np
from native_ymd import NativeTrim, SideslipTrim, load, solve_point


def recover(package, directory):
    report = json.loads((directory / "report.json").read_text())
    if "locked_recovery_wall_s" in report:
        raise ValueError("Locked recovery already recorded; use a fresh grid")
    started = time.perf_counter()
    system = load(package)
    base = NativeTrim(system, package, 15)
    _, origin, _ = solve_point(system, package, 15, 0, 0, np.r_[base.seed(), 0.0], base.reference)
    if not origin["accepted"] or not origin["locked"]:
        raise RuntimeError("No admissible locked-mode seed at the origin")
    checkpoint = system.frozen_checkpoint()
    for index, original in enumerate(report["cases"]):
        if original["accepted"]:
            continue
        beta, steer = original["beta_deg"], original["steering_deg"]
        neighbors = sorted(
            [r for r in report["cases"] if r["accepted"]],
            key=lambda r: abs(r["beta_deg"] - beta) + abs(r["steering_deg"] - steer) / 10,
        )[:3]
        attempts = []
        for neighbor in neighbors:
            p = np.load(directory / f"b{neighbor['beta_deg']:g}_d{neighbor['steering_deg']:g}.npz")
            x, dx, z = p["x"].copy(), p["xdot"].copy(), p["z"].copy()
            controls = p["point"][-4:]
            system.restore_frozen(checkpoint)
            system.torque = controls[-1]
            x[41] = 0
            u = np.array([max(controls[0], 0), max(-controls[0], 0), controls[1]])
            system.residual(0, x, dx, z, u)
            trim = SideslipTrim(system, package, 15, np.deg2rad(beta))
            seed = np.r_[x, z, dx[trim.free], controls]
            tick = time.perf_counter()
            try:
                point, row, trim = solve_point(
                    system, package, 15, np.deg2rad(beta), np.deg2rad(steer), seed, base.reference
                )
                attempts.append(row)
                if row["accepted"]:
                    x, dx, z, u, _ = trim.unpack(point[:-1])
                    np.savez(
                        directory / f"b{beta:g}_d{steer:g}.npz",
                        point=point,
                        x=x,
                        xdot=dx,
                        z=z,
                        inputs=system.inputs(u),
                    )
                    report["cases"][index] = dict(
                        row, previous_attempt=original, locked_recovery_attempts=attempts
                    )
                    break
            except (RuntimeError, ValueError) as exc:
                attempts.append(
                    dict(accepted=False, error=str(exc), wall_s=time.perf_counter() - tick)
                )
        else:
            report["cases"][index] = dict(original, locked_recovery_attempts=attempts)
        print(beta, steer, report["cases"][index]["accepted"], flush=True)
    report["locked_recovery_wall_s"] = time.perf_counter() - started
    report["prior_grid_wall_s"] = report["wall_s"]
    report["wall_s"] += report["locked_recovery_wall_s"]
    (directory / "report.json").write_text(json.dumps(report, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("package", type=Path)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    recover(args.package, args.directory)
