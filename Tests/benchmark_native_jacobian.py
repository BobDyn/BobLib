"""Compare native Jacobian assembly on identical frozen equations and states.

This microbenchmark measures matrix construction, not complete GGV generation.
The baseline runtime comes from the package; the candidate comes from Tools.
"""
from __future__ import annotations

import tool_paths  # noqa: F401

# isort: split
import argparse
import importlib.util
import json
import time
from functools import partial
from pathlib import Path

import numpy as np
from native_trim import NativeTrim, solve_with_modes


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def benchmark(package, output, repeats=5):
    original = load(package / '_runtime.py', 'original_runtime')
    candidate = load(Path(__file__).resolve().parents[1] / 'Tools/native/dae_system.py', 'candidate_runtime')
    system = candidate.System(package, overrides={'initialVel': 15})
    trim = NativeTrim(system, package, 15)
    seed = trim.seed()
    results = []
    for ax, ay in [(0., 0.), (0., 8.)]:
        trim, seed, row = solve_with_modes(trim, seed, ax, ay, package)
        if not row['accepted']:
            raise RuntimeError('Benchmark operating point failed native acceptance')
        x, dx, z, inputs, _ = trim.unpack(seed)
        checkpoint = system.frozen_checkpoint()
        calls = {
            'original': partial(original.System.jacobian, system, 0, x, dx, z, inputs),
            'cached_full': partial(system.jacobian, 0, x, dx, z, inputs),
            'algebraic_only': partial(system.algebraic_jacobian, 0, x, dx, z, inputs),
        }
        matrices = {}
        for name, call in calls.items():
            system.restore_frozen(checkpoint)
            matrices[name] = call()
        np.testing.assert_array_equal(matrices['original'].toarray(), matrices['cached_full'].toarray())
        old = matrices['original'][:, system.nx:]
        difference = matrices['algebraic_only'] - old
        relative = float(np.linalg.norm(difference.data) / max(1., np.linalg.norm(old.data)))
        if relative > 1e-6:
            raise RuntimeError(f'Algebraic Jacobian changed: relative error {relative}')
        timings = {name: [] for name in calls}
        for i in range(repeats):
            # Alternate execution order to reduce clock/load ordering bias.
            for name in list(calls)[::1 if i % 2 == 0 else -1]:
                system.restore_frozen(checkpoint)
                started = time.perf_counter()
                calls[name]()
                timings[name].append(time.perf_counter() - started)
        results.append(dict(ax=ax, ay=ay, native_residual=row['residual_max'],
                            algebraic_relative_difference=relative, full_bitwise_equal=True,
                            timings=timings, median_s={k:float(np.median(v)) for k,v in timings.items()}))
    report = dict(scope=__doc__, model=system.metadata, repeats=repeats, cases=results,
                  original_colors=len(np.unique(system.colors)),
                  algebraic_colors=len(system._jacobian_plan(True)[3]))
    output.write_text(json.dumps(report, indent=2))
    print(json.dumps({k:v for k,v in report.items() if k!='model'}, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('package', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--repeats', type=int, default=5)
    args = parser.parse_args()
    if args.repeats < 1:
        parser.error('Use at least one repetition')
    benchmark(args.package.resolve(), args.output.resolve(), args.repeats)
