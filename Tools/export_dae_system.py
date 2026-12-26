#!/usr/bin/env python3
"""Export native, index-reduced Modelica DAE residuals and a Python interface.

Requires the local OpenModelica C runtime and compiler. No FMU is built or used.
Generated artifacts are local research builds, not portable wheels.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import platform
import re
import shutil
import subprocess
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FLAGS = ('--daeMode --generateDynamicJacobian=numeric '
         '--ignoreCommandLineOptionsAnnotation=true --ignoreSimulationFlagsAnnotation=true')


def bridge_makefile(generated, *, lto=False, jobs=2):
    # Preserve compiler-selected external libraries, including Modelica tables.
    links = [line for line in generated.splitlines()
             if line.startswith('\t$(CC) -shared ') and 'model$(DLLEXT)' in line]
    if len(links) != 1:
        raise ValueError('Unsupported OpenModelica shared-library makefile layout')
    link = links[0].replace('model$(DLLEXT)', 'bridge.so').replace('$(OFILES)', '$(OFILES) bridge.o')
    flags = '-DOMC_DISABLE_OPT= -O2 -ffp-contract=off'
    targets = '$(filter model_16dae%.o,$(OFILES))'
    if lto:
        targets += ' model_functions.o'
        flags += f' -fno-semantic-interposition -flto={jobs}'
        # Last optimization flag wins over the compiler makefile's -Os.
        link += f' -O2 -ffp-contract=off -fno-semantic-interposition -flto={jobs}'
    # OpenModelica may select Clang. The optional -flto=N syntax requires GCC. Set it
    # here because later Lite build stages run this makefile again.
    compiler = 'CC = gcc\n' if lto else ''
    return ('include model.makefile\n' + compiler
            + f'{targets}: CFLAGS += {flags}\n'
            + 'bridge.so: $(MAINOBJ) $(OFILES) bridge.o\n'
            + link + ' -Wl,-z,defs\n')


def export_system(name, output, *, source='', load_files=(), jobs=2, timeout=900, lto=False):
    """Generate residual C sources, compiler sparsity, and a Python-loadable library.

    Parameters
    ----------
    name : str
        Qualified Modelica model name.
    output : Path
        New Python package directory; existing packages are never overwritten.
    source : str
        Optional wrapper defining the experiment and its calibration.
    load_files : sequence of Path
        Additional Modelica definitions loaded before the wrapper.
    jobs : int
        Maximum compiler parallelism.
    timeout : float
        Timeout for each translation and compilation subprocess, in seconds.
    lto : bool
        Enable link-time optimization of the residual evaluator.
    """
    if platform.system() != 'Linux':
        raise ValueError('The native DAE bridge currently supports Linux only')
    if not re.fullmatch(r'[A-Za-z_]\w*(?:\.[A-Za-z_]\w*)*', name):
        raise ValueError('Expected an unquoted qualified Modelica class name')
    output = Path(output).resolve()
    if not output.name.isidentifier() or jobs < 1 or timeout <= 0:
        raise ValueError('Use a Python package name and positive jobs/timeout')
    output.mkdir(parents=True, exist_ok=False)
    work = output / '_build'
    work.mkdir()
    started = time.perf_counter()
    wrapper = work / 'System.mo'
    wrapper.write_text(source)
    loads = [ROOT / 'BobLib/package.mo', *(Path(p).resolve() for p in load_files)]
    if source:
        loads.append(wrapper)
    script = '\n'.join([
        'loadModel(Modelica, {"4.1.0"});',
        'loadModel(VehicleInterfaces, {"2.0.2"});',
        *(f'loadFile({json.dumps(str(p))});' for p in loads),
        f'setCommandLineOptions({json.dumps(FLAGS + f" --numProcs={jobs}")});',
        f'translateModel({name}, fileNamePrefix="model");',
        'getErrorString();',
    ])
    (work / 'export.mos').write_text(script)
    with (work / 'export.log').open('w') as log:
        subprocess.run(['omc', 'export.mos'], cwd=work, stdout=log, stderr=subprocess.STDOUT,
                       check=True, timeout=timeout)
    translated = time.perf_counter()
    diagnostics = (work / 'export.log').read_text()
    if 'Error:' in diagnostics or not (work / 'model_16dae.c').is_file():
        raise RuntimeError(f'Native DAE generation failed; inspect {work / "export.log"}')
    residual_source = '\n'.join(p.read_text() for p in sorted(work.glob('model_16dae*.c')))
    if re.search(r'\bsolve_(?:linear|nonlinear|mixed)_system\s*\(', residual_source):
        raise RuntimeError('Unexpected inner system solver in native DAE residual code')
    shutil.copy2(ROOT / 'Tools/native/dae_bridge.c', work / 'bridge.c')
    (work / 'bridge.makefile').write_text(bridge_makefile(
        (work / 'model.makefile').read_text(), lto=lto, jobs=jobs))
    build_log = work / 'build.log'
    with build_log.open('w') as log:
        result = subprocess.run(['make', '-f', 'bridge.makefile', f'-j{jobs}', 'bridge.so'],
                                cwd=work, stdout=log, stderr=subprocess.STDOUT, timeout=timeout)
    if result.returncode:
        tail = build_log.read_text(errors='replace')[-3000:]
        raise RuntimeError(f'Native DAE build failed in {work}:\n{tail}')
    compiled = time.perf_counter()
    shutil.copy2(ROOT / 'Tools/native/dae_system.py', output / '_runtime.py')
    (output / 'requirements.txt').write_text('numpy\nscipy\n')
    (output / '__init__.py').write_text(
        'from pathlib import Path\nfrom ._runtime import System\n\n'
        'def load(**kwargs):\n    return System(Path(__file__).resolve().parent, **kwargs)\n')
    metadata = {
        'model': name, 'interface': 'native_dae', 'flags': FLAGS,
        'compiler': subprocess.check_output(['omc', '--version'], text=True).strip(),
        'residual': 'F(t,x,xdot,z,u)', 'jacobian': 'compiler-colored finite difference',
        'residual_optimization': '-DOMC_DISABLE_OPT= -O2 -ffp-contract=off',
        'link_time_optimization': lto,
        'runtime_context': 'cached owner-thread stack bounds; per-call exception context',
        'mode_policy': 'fixed mode during residual trials; explicit native event iteration',
        'lifetime': 'one instance per process; process exit releases runtime',
        'portable': False,
        'platform': {'system': platform.system(), 'machine': platform.machine()},
        'representation': 'OpenModelica index-reduced DAE; not the original flattened symbolic equations',
        'translation_seconds': translated - started,
        'compilation_seconds': compiled - translated,
        'build_seconds': time.perf_counter() - started,
        'sha256': {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                   for p in (work / 'model_16dae.c', work / 'bridge.so', work / 'model_init.xml')},
    }
    (output / 'system.json').write_text(json.dumps(metadata, indent=2) + '\n')
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('model')
    parser.add_argument('output', type=Path)
    parser.add_argument('--source', type=Path)
    parser.add_argument('--load', action='append', type=Path, default=[])
    parser.add_argument('--lto', action='store_true', help='Enable GCC link-time optimization')
    parser.add_argument('--jobs', type=int, default=2)
    parser.add_argument('--timeout', type=float, default=900)
    args = parser.parse_args()
    print(export_system(args.model, args.output,
                        source=args.source.read_text() if args.source else '',
                        load_files=args.load, jobs=args.jobs, timeout=args.timeout, lto=args.lto))


if __name__ == '__main__':
    main()
