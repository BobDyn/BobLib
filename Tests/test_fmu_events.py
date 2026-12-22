"""CS must localize state events and retain scheduled events in the same step."""
import importlib.util
import os
import shutil
from pathlib import Path

import pytest


@pytest.mark.skipif(os.environ.get('BOBLIB_TEST_FMU_RUNTIME') != '1',
                    reason='Set BOBLIB_TEST_FMU_RUNTIME=1 to build the compiler reproducer')
def test_cs_event_localization(tmp_path, monkeypatch):
    if any(shutil.which(tool) is None for tool in ('omc', 'clang', 'cmake')):
        pytest.skip('OpenModelica, Clang and CMake are required')
    fmpy = pytest.importorskip('fmpy')
    from fmpy.fmi1 import FMICallException

    root = Path(__file__).resolve().parents[1]
    spec = importlib.util.spec_from_file_location('event_export', root/'Tools/export_fmu.py')
    exporter = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(exporter)
    monkeypatch.setattr(exporter, 'parameter_manifest', lambda *args, **kwargs: {})
    runtime = exporter.fmu_runtime
    edits = runtime.source_edits
    source = '''model EventLocalization
  parameter Real period=0.125 annotation(Evaluate=false);
  output Real x(start=0, fixed=true);
  output Integer crossings(start=0, fixed=true);
  output Integer ticks(start=0, fixed=true);
  output Real lastCrossing(start=0, fixed=true);
equation
  der(x)=1;
  when x >= period then
    reinit(x,0);
    crossings=pre(crossings)+1;
    lastCrossing=time;
  end when;
  when sample(0.1,0.1) then
    ticks=pre(ticks)+1;
  end when;
end EventLocalization;
'''
    # The step fails within rounding of an event, or the events come late.
    monkeypatch.setattr(runtime, 'source_edits',
                        lambda *args: runtime.solver_edits() + runtime.tolerance_edits())
    archive = exporter.build_source('EventLocalization', source, tmp_path/'uncorrected',
        2, {'kind':'compiler-regression'}, controller=True)
    try:
        final = fmpy.simulate_fmu(str(archive), stop_time=1.05, output_interval=.05,
            relative_tolerance=1e-9, output=['x','crossings'])[-1]
    except FMICallException:
        pass
    else:
        assert abs(final['x']-.05) > .01 or final['crossings'] != 8

    monkeypatch.setattr(runtime, 'source_edits', edits)
    archive = exporter.build_source('EventLocalization', source, tmp_path/'corrected',
        2, {'kind':'compiler-regression'}, controller=True)
    final = fmpy.simulate_fmu(str(archive), stop_time=1.05, output_interval=.05,
        relative_tolerance=1e-9, output=['x','crossings','ticks','lastCrossing'])[-1]
    assert final['crossings'] == 8
    assert final['ticks'] == 10
    assert abs(final['lastCrossing']-1) < 1e-7
    assert abs(final['x']-.05) < 1e-7

    # Several state crossings must be handled within one communication step.
    dense = fmpy.simulate_fmu(str(archive), stop_time=1.05, output_interval=.35,
        relative_tolerance=1e-9, start_values={'period':.03125},
        output=['x','crossings','ticks','lastCrossing'])[-1]
    assert dense['crossings'] == 33
    assert dense['ticks'] == 10
    assert abs(dense['lastCrossing']-1.03125) < 1e-7
    assert abs(dense['x']-.01875) < 1e-7
