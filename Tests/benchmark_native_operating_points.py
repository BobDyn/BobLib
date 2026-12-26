"""Benchmark the native trim solver against prescribed acceleration targets."""
import tool_paths  # noqa: F401

# isort: split
import argparse
import importlib.util
import json
import time
from pathlib import Path

import numpy as np
from native_trim import NativeTrim, solve_with_modes


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("package", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--speed", type=float, default=15)
    parser.add_argument("--braking", action="store_true")
    parser.add_argument("--targets", type=float, nargs="+", help="Sequence of ax ay pairs in m/s2")
    parser.add_argument("--continuation-speeds", type=float, nargs="+",
                        help="Continue accepted states to these speeds after the initial cases")
    args = parser.parse_args()
    if args.continuation_speeds and (not np.isfinite(args.continuation_speeds).all()
                                    or min(args.continuation_speeds) <= 0):
        parser.error("Continuation speeds must be finite and positive")
    if args.targets and (len(args.targets) % 2 or not np.isfinite(args.targets).all()):
        parser.error('--targets requires finite ax ay pairs')
    args.output.mkdir(parents=True, exist_ok=False)
    spec = importlib.util.spec_from_file_location(
        "native_dae_runtime", args.package / "_runtime.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    system = module.System(args.package, overrides={"initialVel": args.speed})
    trim = NativeTrim(system, args.package, args.speed)
    started = time.perf_counter()
    seed = trim.seed(braking=args.braking)
    seed_s = time.perf_counter() - started
    rows = []
    cases = (
        [(-1, 0), (-2, 0), (-1, 1), (-1, 2)]
        if args.braking
        else [(0, 0), (1, 0), (0, 1), (0, 2), (0, 4), (1, 4)]
    )
    if args.targets:
        cases = list(zip(args.targets[::2], args.targets[1::2], strict=True))
    for speed in [args.speed, *(args.continuation_speeds or [])]:
        ratio = speed / trim.speed
        # Predictor only; all states and algebraics are corrected by the DAE.
        seed[[11, 12, 13, 17, 23, 29, 35, 41, 43]] *= ratio
        seed[[5, 6, 7]] /= ratio
        seed[-1] /= ratio
        trim.speed = speed
        for ax, ay in cases:
            trim, candidate, row = solve_with_modes(trim, seed, ax, ay, args.package)
            row["seed_s"] = seed_s
            rows.append(row)
            np.savez(args.output / f"point_{len(rows)}.npz", y=candidate)
            if row["accepted"]:
                seed = candidate
            print(json.dumps(row), flush=True)
            (args.output / "report.json").write_text(json.dumps(rows, indent=2))
            if not row["accepted"]:
                # A failed event/continuous solve may leave a different active mode.
                # Do not reuse an earlier state's coordinates in that new mode.
                return



if __name__ == "__main__":
    main()
