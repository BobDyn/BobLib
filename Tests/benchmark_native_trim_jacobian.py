"""Compare trim Jacobian assembly strategies against the original columnwise method."""
from __future__ import annotations

import tool_paths  # noqa: F401

# isort: split
import argparse
import hashlib
import json
import time
from pathlib import Path

import numpy as np
from benchmark_native_ggv import load_system
from native_trim import NativeTrim, solve_with_modes
from scipy.sparse import csc_matrix, hstack, vstack


def reference_jacobian(trim, y, base, *, blocks=False):
    """Original finite differences; optionally assemble columns as two blocks."""
    x, dx, z, u, _ = trim.unpack(y)
    algebraic = trim.s.algebraic_jacobian(0, x, dx, z, u)
    trials = hasattr(trim.s, 'prepare_trials')
    if trials:
        trim.s.prepare_trials(0, x, dx, z, u)
    bottom = np.zeros((trim.size-trim.nr, trim.s.nz))
    for k in trim.shaft_columns:
        h = 1e-6*max(1, abs(y[49+k]))
        shifted = y.copy()
        shifted[49+k] += h
        bottom[:, k] = (trim.residual(shifted, trial=trials)[trim.nr:]-base[trim.nr:])/h
    columns = []
    for k in [*range(49), *range(trim.nr, trim.size)]:
        h = 1e-6*max(.01, abs(y[k]))
        shifted = y.copy()
        shifted[k] += h
        value = (trim.residual(shifted, trial=trials)-base)/h
        columns.append(value if blocks else csc_matrix(value[:, None]))
    middle = vstack([algebraic, csc_matrix(bottom)])
    if blocks:
        values = np.column_stack(columns)
        return hstack([csc_matrix(values[:, :49]), middle,
                       csc_matrix(values[:, 49:])], format='csc')
    return hstack([*columns[:49], middle, *columns[49:]], format='csc')


def benchmark(package, output, repetitions=12):
    system = load_system(package, 15.)
    trim = NativeTrim(system, package, 15.)
    seed = trim.seed()
    rng = np.random.default_rng(73852)
    rows = []
    methods = {'original': lambda y, r: reference_jacobian(trim, y, r),
               'blocks': lambda y, r: reference_jacobian(trim, y, r, blocks=True),
               'blocks_and_invariants': lambda y, r: trim.jacobian(y, r)}
    for ax, ay in [(0., 0.), (0., 8.), (0., 16.)]:
        trim, seed, root = solve_with_modes(trim, seed, ax, ay, package)
        if not root['accepted']:
            raise RuntimeError('Root failed acceptance')
        # Include off-root vectors and both sides of the signed-pedal switch.
        points = [seed.copy()]
        for pedal in [-.02, -1e-9, 0., 1e-9, .02]:
            point = seed + rng.normal(size=seed.size)*1e-7*np.maximum(1, abs(seed))
            point[-3] = pedal
            points.append(point)
        for point in points:
            base = trim.residual(point)
            expected = reference_jacobian(trim, point, base)
            for method in methods.values():
                actual = method(point, base)
                np.testing.assert_array_equal(actual.indptr, expected.indptr)
                np.testing.assert_array_equal(actual.indices, expected.indices)
                np.testing.assert_array_equal(actual.data, expected.data)
        base = trim.residual(seed)
        timings = {name: [] for name in methods}
        for repetition in range(repetitions):
            names = list(methods)
            if repetition % 2:
                names.reverse()
            for name in names:
                start = time.perf_counter()
                methods[name](seed, base)
                timings[name].append(time.perf_counter()-start)
        rows.append(dict(ax=ax, ay=ay, locked=root['locked'], exact_comparisons=len(points),
                         median_s={k:float(np.median(v)) for k,v in timings.items()},
                         timings_s=timings))
        print({k:v for k,v in rows[-1].items() if k!='timings_s'}, flush=True)
    source = Path(__file__).resolve().parents[1] / 'Tools/native/native_trim.py'
    output.write_text(json.dumps(dict(cases=rows, package=str(package),
        source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
        scope='Single-process Jacobian microbenchmark, alternating order; no map timing claim.'), indent=2)+'\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('package', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--repetitions', type=int, default=12)
    args = parser.parse_args()
    if args.repetitions < 2:
        parser.error('Use at least two repetitions')
    benchmark(args.package.resolve(), args.output.resolve(), args.repetitions)
