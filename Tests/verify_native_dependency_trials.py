"""Compare dependency trials with full native equations at locked/sliding roots."""
from __future__ import annotations

import tool_paths  # noqa: F401

# isort: split
import argparse
import importlib.util
import json
from pathlib import Path

import numpy as np
from native_trim import NativeTrim, solve_with_modes


def verify(package, output, samples=200):
    spec = importlib.util.spec_from_file_location('verified_runtime', package/'_runtime.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    system = module.System(package, overrides={'initialVel': 15})
    if not hasattr(system, 'prepare_trials'):
        raise ValueError('Package does not provide dependency trials')
    trim = NativeTrim(system, package, 15)
    seed = trim.seed()
    rng = np.random.default_rng(73852)
    cases = []
    for ax, ay in [(0.,0.), (0.,8.), (0.,16.)]:
        trim, seed, row = solve_with_modes(trim, seed, ax, ay, package)
        if not row['accepted']:
            raise RuntimeError('Verification root did not pass native acceptance')
        base = trim.residual(seed)
        partial = trim.jacobian(seed, base)
        prepare, trial = system.prepare_trials, system.trial_residual
        try:
            system.prepare_trials = system.residual
            system.trial_residual = system.residual
            full = trim.jacobian(seed, base)
        finally:
            system.prepare_trials, system.trial_residual = prepare, trial
        difference = partial-full
        if np.any(difference.data != 0):
            raise AssertionError('Dependency trim Jacobian differs from full evaluation')
        x, dx, z, inputs, _ = trim.unpack(seed)
        names = [*trim.output_names, 'motor.motor.shaftDirection', 'vcu.vcu.speedDirection']
        for _ in range(samples):
            vectors = [a.copy() for a in (x, dx, z, inputs)]
            for group in rng.choice(4, size=rng.integers(1,5), replace=False):
                indices = rng.choice(len(vectors[group]), size=min(len(vectors[group]),
                                     rng.integers(1,12)), replace=False)
                vectors[group][indices] += (rng.normal(size=len(indices))*1e-5
                                           * np.maximum(1,abs(vectors[group][indices])))
            system.prepare_trials(0, x, dx, z, inputs)
            got = system.trial_residual(0, *vectors)
            outputs, mode = system.read(names), system.mode_signature()
            expected = system.residual(0, *vectors)
            np.testing.assert_array_equal(got, expected)
            if outputs != system.read(names) or mode != system.mode_signature():
                raise AssertionError('Dependency output or mode differs from full evaluation')
        cases.append(dict(ax=ax, ay=ay, locked=row['locked'], residual=row['residual_max'],
                          jacobian_exactly_equal=True, random_trials_equal=samples,
                          outputs_and_modes_equal=True))
    report = dict(package_metadata=system.metadata, cases=cases, scope=__doc__)
    output.write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(cases, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('package', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--samples', type=int, default=200)
    args = parser.parse_args()
    if args.samples<1:
        parser.error('Use at least one random trial')
    verify(args.package.resolve(), args.output.resolve(), args.samples)
