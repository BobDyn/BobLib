#!/usr/bin/env python3
"""Export structured Modelica equations and a Python-importable compiled system."""
from __future__ import annotations

import argparse
import hashlib
import json
import re
import shutil
import subprocess
import time
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

try:
    from . import export_fmu
except ImportError:
    import export_fmu

ROOT = Path(__file__).resolve().parents[1]


def patch_model_exchange(source: str) -> str:
    """Guard known OMC ME cache and state-reset defects in exported runtime copies."""
    def replace_in_function(text, start, end, old, new):
        a, b = text.index(start), text.index(end, text.index(start))
        section = text[a:b]
        if section.count(old) != 1:
            raise ValueError('Unsupported OpenModelica ME runtime: ' + start)
        return text[:a] + section.replace(old, new) + text[b:]

    ode = 'comp->fmuData->callback->functionODE(comp->fmuData, comp->threadData);'
    for function, following in [('internalGetDerivatives', 'fmi2GetDerivatives'),
                                ('internalGetEventIndicators', 'fmi2GetEventIndicators')]:
        source = replace_in_function(source, 'fmi2Status ' + function + '(',
            'fmi2Status ' + following + '(', ode, ode + "\n" +
            '      comp->fmuData->callback->functionAlgebraics(comp->fmuData, comp->threadData);\n' +
            '      comp->fmuData->callback->output_function(comp->fmuData, comp->threadData);')
    # Trial evaluations must not commit discrete pre-values before event iteration.
    source = replace_in_function(source, 'fmi2Status updateIfNeeded(', 'fmi2Status fmi2SetDebugLogging(',
        'storePreValues(comp->fmuData);',
        'if (comp->state != model_state_me_continuous_time_mode) storePreValues(comp->fmuData);')
    # updateDiscreteSystem can consume needToIterate after reinit. Compare actual
    # state values across the event so an ME integrator reliably resets its history.
    start = source.index('fmi2Status internalEventUpdate(')
    # Bound by the next FMI helper, independent of compiler whitespace.
    section = source[start:source.index('fmi2Status updateIfNeeded(', start)]
    anchor = '    updateDiscreteSystem(comp->fmuData, threadData);'
    after = '    comp->fmuData->callback->functionDAE(comp->fmuData, comp->threadData);'
    if section.count(anchor) != 1 or section.count(after) != 1:
        raise ValueError('Unsupported OpenModelica ME event-update layout')
    section = section.replace(anchor,
        '#if NUMBER_OF_STATES > 0\n'
        '    fmi2Real boblib_states_before[NUMBER_OF_STATES];\n'
        '    for (i=0; i<NUMBER_OF_STATES; ++i) boblib_states_before[i]=getReal(comp, vrStates[i]);\n'
        '#endif\n' + anchor)
    section = section.replace(after, after + '\n#if NUMBER_OF_STATES > 0\n'
        '    for (i=0; i<NUMBER_OF_STATES; ++i) {\n'
        '      if (boblib_states_before[i] != getReal(comp, vrStates[i]))\n'
        '        eventInfo->valuesOfContinuousStatesChanged = fmi2True;\n'
        '    }\n#endif')
    end = source.index('fmi2Status updateIfNeeded(', start)
    return source[:start] + section + source[end:]


def compile_model_exchange(archive: Path, work: Path, jobs: int, timeout: float) -> Path:
    """Compile a source FMU with guarded Model Exchange runtime fixes."""
    unpacked = work / 'unpacked'
    if archive.is_file():
        with zipfile.ZipFile(archive) as zipped:
            zipped.extractall(unpacked)
    else:
        candidates = [p for p in work.glob('*.fmutmp') if (p / 'modelDescription.xml').is_file()]
        if len(candidates) != 1:
            raise RuntimeError('Compiler did not produce FMI sources')
        shutil.move(candidates[0], unpacked)
    sources = unpacked / 'sources'
    initializer = sources / 'model_init_fmu.c'
    initializer.write_text(export_fmu.split_initializer(initializer.read_text(), 'model'))
    with (sources / 'CMakeLists.txt').open('a') as stream:
        stream.write('\nset_source_files_properties(model_init_fmu.c PROPERTIES COMPILE_OPTIONS "-O0")\n')
    homotopy = sources / 'simulation/solver/nonlinearSolverHomotopy.c'
    if homotopy.is_file():
        homotopy.write_text(export_fmu.guard_homotopy_initial_guess(homotopy.read_text()))
    interface = unpacked / 'sources/fmi-export/fmu2_model_interface.c'
    interface.write_text(patch_model_exchange(interface.read_text()))
    for name, command in [('configure', ['cmake', '-S', str(unpacked / 'sources'), '-B', str(work / 'cmake'),
                                         '-DCMAKE_C_COMPILER=clang', '-DNEED_CVODE=OFF']),
                          ('build', ['cmake', '--build', str(work / 'cmake'), '--parallel', str(jobs),
                                     '--target', 'install'])]:
        with (work / (name + '.log')).open('w') as stream:
            subprocess.run(command, stdout=stream, stderr=subprocess.STDOUT, check=True, timeout=timeout)
    result = work / 'patched.fmu'
    with zipfile.ZipFile(result, 'w', zipfile.ZIP_DEFLATED) as zipped:
        for path in sorted(unpacked.rglob('*')):
            if path.is_file():
                zipped.write(path, path.relative_to(unpacked))
    return result


def export_system(name: str, source: str, output: Path, *, jobs: int = 2,
                  timeout: float = 900, vehicle_configuration: dict | None = None,
                  load_files: tuple[Path, ...] = ()) -> Path:
    """Build a new importable package; refuse to overwrite existing results.

    Parameters
    ----------
    name : str
        Fully qualified Modelica class to export.
    source : str
        Optional Modelica wrapper loaded after library and additional files.
    output : pathlib.Path
        New package directory, whose basename must be a Python identifier.
    jobs : int
        Maximum compiler build workers.
    timeout : float
        Timeout in seconds for each direct OpenModelica invocation.
    vehicle_configuration : dict, optional
        Validate the existing vehicle calibration contract on the Model Exchange export.
    load_files : tuple[pathlib.Path, ...]
        Additional Modelica sources for custom systems.
    """
    if not re.fullmatch(r'[A-Za-z_]\w*(?:\.[A-Za-z_]\w*)*', name):
        raise ValueError('Expected an unquoted qualified Modelica class name')
    output = output.resolve()
    if not output.name.isidentifier() or jobs < 1 or timeout <= 0:
        raise ValueError('Use a Python package directory name, positive jobs and timeout')
    output.mkdir(parents=True, exist_ok=False)
    work = output / '_build'
    work.mkdir()
    started = time.perf_counter()
    identity = export_fmu.source_fingerprint(ROOT)
    loads = tuple(path.resolve() for path in load_files)
    extra_hashes = {path.as_posix(): hashlib.sha256(path.read_bytes()).hexdigest() for path in loads}
    wrapper = work / 'System.mo'
    wrapper.write_text(source)
    libraries = export_fmu.ARCHITECTURES['libraries']
    prefix = '\n'.join([
        f'loadModel(Modelica, {{{json.dumps(libraries["Modelica"])}}});',
        f'loadModel(VehicleInterfaces, {{{json.dumps(libraries["VehicleInterfaces"])}}});',
        f'loadFile({json.dumps((ROOT / "BobLib/package.mo").as_posix())});',
        *(f'loadFile({json.dumps(path.as_posix())});' for path in loads),
        *([f'loadFile({json.dumps(wrapper.as_posix())});'] if source else []),
        f'setCommandLineOptions({json.dumps(export_fmu.FLAGS + f" --numProcs={jobs}")});',
    ])

    def omc(script_name, body):
        script = work / script_name
        script.write_text(prefix + '\n' + body + '\ngetErrorString();\n')
        log = script.with_suffix('.log')
        with log.open('w') as stream:
            subprocess.run(['omc', script.as_posix()], cwd=work, stdout=stream,
                           stderr=subprocess.STDOUT, check=True, timeout=timeout)
        return log

    log = omc('equations.mos', f'dumpXMLDAE({name}, translationLevel="backEnd", '
              'addOriginalAdjacencyMatrix=true, addSolvingInfo=true, addMathMLCode=true, '
              'dumpResiduals=false, fileNamePrefix="equations");')
    equations = work / 'equations.xml'
    if not equations.is_file():
        raise RuntimeError(f'No DAE export produced; inspect {log}')
    if ET.parse(equations).getroot().tag != 'dae':
        raise ValueError('Unexpected DAE export schema')
    shutil.copy2(equations, output / 'equations.xml')
    log = omc('compile.mos', f'buildModelFMU({name}, version="2.0", fmuType="me", '
              'fileNamePrefix="model", platforms={""});')
    archive = compile_model_exchange(work / 'model.fmu', work, jobs, timeout)
    if vehicle_configuration is not None:
        calibration = export_fmu.parameter_manifest(work / 'unpacked/modelDescription.xml')
        export_fmu.validate_record_inventory(name, wrapper, work, calibration, output)
        (output / 'calibration.json').write_text(json.dumps(calibration, indent=2) + '\n')
    shutil.copy2(archive, output / 'model.fmu')
    # Import only after compilation; the export requires no running FMI instance.
    from fmpy import read_model_description
    description = read_model_description(str(output / 'model.fmu'))
    if description.fmiVersion != '2.0' or description.modelExchange is None:
        raise ValueError('Export did not contain FMI 2.0 Model Exchange')
    if identity != export_fmu.source_fingerprint(ROOT) or any(
        hashlib.sha256(Path(path).read_bytes()).hexdigest() != digest for path, digest in extra_hashes.items()
    ):
        raise RuntimeError('Sources changed during export; rebuild from stable sources')
    shutil.copy2(ROOT / 'Tools/python_system.py', output / '_runtime.py')
    (output / '__init__.py').write_text(
        '"""Generated Modelica system: compiled equations with a Python interface."""\n'
        'from pathlib import Path\nfrom ._runtime import System\n\n'
        'def load():\n    return System(Path(__file__).resolve().parent)\n')
    (output / 'requirements.txt').write_text('fmpy>=0.3.29,<0.4\nnumpy>=1.26\n')
    (output / 'example.py').write_text(
        '"""Run as python -m <package>.example [duration_seconds]."""\n'
        'import sys\nfrom . import load\n\n'
        'system = load()\n'
        'with system.initialize() as point:\n'
        '    x = point.initial_state\n'
        '    dx = point.rhs(point.initial_time, x)\n'
        '    print("States:", point.state_names)\n'
        '    print("Consistent residual:", point.residual(point.initial_time, x, dx))\n'
        '# Fresh simulation, with event handling. Do not integrate rhs blindly across events.\n'
        'result = system.simulate(float(sys.argv[1]) if len(sys.argv) > 1 else 0.1,\n'
        '                         outputs=list(system.state_names[:3]))\n'
        'print(result[-1])\n')
    files = ('model.fmu', 'equations.xml', '_runtime.py')
    manifest = {
        'schema': 'boblib.python-system.v1', 'model': name,
        'residual_form': 'xdot - f(t,x,u); algebraic constraints solved inside compiled Modelica model',
        'residual_modes': 'fixed initialized discrete mode; event indicators exposed; no automatic trim acceptance',
        'equation_translation_level': 'backEnd',
        'runtime_fixes': ['me_algebraic_refresh', 'me_preserve_pre_values', 'me_report_state_resets',
                          'split_metadata_initializer', 'homotopy_initial_guess_return'],
        'states': [d.variable.derivative.name for d in description.derivatives],
        'variables': [{'name': v.name, 'type': v.type, 'causality': v.causality,
                       'variability': v.variability, 'unit': v.unit, 'description': v.description}
                      for v in description.modelVariables],
        'event_indicators': description.numberOfEventIndicators,
        'source': identity, 'additional_sources': extra_hashes,
        'wrapper_sha256': hashlib.sha256(source.encode()).hexdigest(),
        'compiler': subprocess.check_output(['omc', '--version'], text=True).strip(),
        'configuration': vehicle_configuration,
        'files': {file: hashlib.sha256((output / file).read_bytes()).hexdigest() for file in files},
        'build_seconds': time.perf_counter() - started,
    }
    (output / 'system.json').write_text(json.dumps(manifest, indent=2) + '\n')
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True, help='New Python package directory')
    parser.add_argument('--model', help='Custom Modelica class; omitted exports the vehicle plant')
    parser.add_argument('--load', action='append', type=Path, default=[], help='Additional Modelica source')
    parser.add_argument('--front', choices=export_fmu.AXLES, default='stabar')
    parser.add_argument('--rear', choices=export_fmu.AXLES, default='stabar')
    parser.add_argument('--differential', choices=export_fmu.ARCHITECTURES['differentials'], default='ClutchLSD')
    parser.add_argument('--front-brakes', choices=export_fmu.ARCHITECTURES['front_brakes'], default='Outboard')
    parser.add_argument('--rear-brakes', choices=export_fmu.ARCHITECTURES['rear_brakes'], default='Outboard')
    parser.add_argument('--jobs', type=int, default=2)
    parser.add_argument('--timeout', type=float, default=900)
    args = parser.parse_args()
    configuration = None
    name, source = args.model, ''
    if name is None:
        configuration = dict(front=args.front, rear=args.rear, differential=args.differential,
                             front_brakes=args.front_brakes, rear_brakes=args.rear_brakes, rotor_effects=True)
        name, source = export_fmu.vehicle_model(**configuration)
    output = export_system(name, source, args.output, jobs=args.jobs, timeout=args.timeout,
                           vehicle_configuration=configuration, load_files=tuple(args.load))
    print(output)


if __name__ == '__main__':
    main()
