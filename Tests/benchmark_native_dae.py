#!/usr/bin/env python3
"""Measure native DAE evaluation/consistency; this is not a GGV benchmark."""
import argparse
import hashlib
import importlib.util
import json
import time
from pathlib import Path

import numpy as np


def benchmark(package, output):
    package, output = Path(package).resolve(), Path(output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    spec = importlib.util.spec_from_file_location('native_dae_runtime', package / '_runtime.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    started = time.perf_counter()
    system = module.System(package)
    initialize_s = time.perf_counter() - started
    x, dx, z = system.initial_state, system.initial_derivative, system.initial_algebraic
    u = np.zeros(system.nu)
    initial = system.residual(0, x, dx, z, u)
    point = system.solve_consistent(inputs=u)
    dx, z = point['xdot'], point['z']
    reference = system.residual(0, x, dx, z, u)
    started = time.perf_counter()
    for _ in range(100):
        system.residual(0, x, dx, z, u)
    residual_s = (time.perf_counter() - started) / 100
    system.residual(0, x, dx, z + 1e-7 * np.maximum(1, np.abs(z)), u)
    repeat_error = float(np.max(np.abs(reference - system.residual(0, x, dx, z, u))))
    started = time.perf_counter()
    jacobian = system.jacobian(0, x, dx, z, u)
    jacobian_s = time.perf_counter() - started
    direction = np.random.default_rng(42).normal(size=system.nr)
    h = 1e-6
    finite_difference = (
        system.residual(0, x + h * direction[:system.nx], dx, z + h * direction[system.nx:], u)
        - system.residual(0, x - h * direction[:system.nx], dx, z - h * direction[system.nx:], u)
    ) / (2 * h)
    direction_error = float(np.linalg.norm(finite_difference - jacobian @ direction)
                            / max(1, np.linalg.norm(finite_difference)))
    report = {
        'interface': 'native_dae', 'scope': 'fixed-mode initial consistency; not steady-state GGV',
        'states': system.nx, 'algebraics': system.nz, 'residuals': system.nr,
        'inputs': system.input_names, 'jacobian_nnz': jacobian.nnz,
        'jacobian_colors': len(np.unique(system.colors)), 'initialization_s': initialize_s,
        'initial_residual_max': float(np.max(np.abs(initial))),
        'consistent_residual_max': point['residual_max'],
        'consistency_iterations': point['iterations'], 'consistency_s': point['wall_s'],
        'residual_s': residual_s, 'jacobian_s': jacobian_s,
        'repeat_error': repeat_error, 'jacobian_direction_relative_error': direction_error,
        'consistent_point_sha256': hashlib.sha256(np.r_[x, dx, z].tobytes()).hexdigest(),
        'export_metadata': system.metadata,
    }
    np.savez(output / 'point.npz', x=x, xdot=dx, z=z, inputs=u)
    (output / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps({k: v for k, v in report.items() if k != 'export_metadata'}, indent=2))
    if point['residual_max'] > 1e-7 or repeat_error != 0 or direction_error > 1e-3:
        raise RuntimeError('Native DAE consistency/repeatability/derivative check failed')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('package', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    benchmark(args.package, args.output)
