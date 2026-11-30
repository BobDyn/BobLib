#!/usr/bin/env python3
"""Build the experimental, ABI-bound native nonlinear solver accelerator.

The library is opt-in: preload it only for a fresh native simulation process.
It does not change the Modelica equations, integrator, or simulation tolerance.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import platform
import shutil
import subprocess
import sys
from pathlib import Path

SOURCE = Path(__file__).with_name('cached_nls.c')


def digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def build(output: Path, *, profile: bool = False) -> Path:
    if platform.system() != 'Linux':
        raise RuntimeError('The experimental solver cache currently supports Linux only')
    omc, compiler = shutil.which('omc'), shutil.which('cc')
    if not omc or not compiler:
        raise RuntimeError('OpenModelica and a C compiler are required')
    version = subprocess.check_output([omc, '--version'], text=True).strip()
    if '1.27.' not in version:
        raise RuntimeError(f'Unvalidated OpenModelica runtime ABI: {version}')
    install = Path(omc).resolve().parent.parent
    runtime = install / 'lib/omc/libSimulationRuntimeC.so'
    headers = [install / 'include/omc/c' / name for name in (
        'simulation_data.h', 'simulation/solver/nonlinearSolverHybrd.h',
        'simulation/solver/nonlinearSystem.h', 'meta/meta_modelica_data.h')]
    output = output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    library = output / 'cached_nls.so'
    command = [compiler, '-shared', '-fPIC', '-O3', '-Wall', '-Wextra', '-Werror',
               f'-I{install / "include/omc/c"}', f'-I{install / "include/omc"}',
               SOURCE.as_posix(), '-o', library.as_posix(),
               f'-L{install / "lib/omc"}', f'-Wl,-rpath,{install / "lib/omc"}',
               '-llapack', '-ldl', '-lm']
    if profile:
        command.insert(1, '-DBOBLIB_PROFILE_NLS')
    subprocess.run(command, check=True, capture_output=True, text=True)
    manifest = dict(schema=1, experimental=True, omc=version, profiling=profile,
                    source_sha256=digest(SOURCE), library_sha256=digest(library),
                    runtime_files={p.as_posix(): digest(p) for p in [runtime, *headers]},
                    command=command,
                    scope='Single simulation instance per process; hybrid algebraic solver only')
    (output / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    return library


def environment(output: Path) -> dict[str, str]:
    """Validate the opt-in library and its installed runtime before launching."""
    manifest = json.loads((output / 'manifest.json').read_text())
    library = (output / 'cached_nls.so').resolve()
    if manifest['schema'] != 1 or digest(library) != manifest['library_sha256']:
        raise RuntimeError('Solver cache library or manifest changed; rebuild it')
    for path, expected in manifest['runtime_files'].items():
        if digest(Path(path)) != expected:
            raise RuntimeError(f'OpenModelica runtime changed; rebuild the solver cache: {path}')
    env = os.environ.copy()
    env['LD_PRELOAD'] = str(library) + ((':' + env['LD_PRELOAD']) if env.get('LD_PRELOAD') else '')
    env.setdefault('OPENBLAS_NUM_THREADS', '1')
    env.setdefault('OMP_NUM_THREADS', '1')
    return env


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--profile', action='store_true', help='Compile inclusive phase timers')
    parser.add_argument('--run', nargs=argparse.REMAINDER,
                        help='Run an existing native executable with the validated cache')
    args = parser.parse_args()
    if args.run:
        result = subprocess.run(args.run, env=environment(args.output))
        sys.exit(result.returncode)
    print(build(args.output, profile=args.profile))
