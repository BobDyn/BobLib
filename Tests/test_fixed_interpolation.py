"""Fixed-table value equivalence and compiler-visible directional derivatives."""

import csv
import shutil
import subprocess
from pathlib import Path

import pytest


def test_fixed_interpolation_values_and_derivatives(tmp_path):
    omc = shutil.which("omc")
    if omc is None:
        pytest.skip("OpenModelica required")
    root = Path(__file__).resolve().parents[1]
    (tmp_path / "Probe.mo").write_text('''model Probe
  parameter Real x[4]={-1,0,2,3} "Fixed nonuniform breakpoints";
  parameter Real y[4]={2,0,6,5} "Fixed ordinates with unequal slopes";
  Real query=-2+6*time;
  Real value=BobLib.Utilities.Math.interpolateFixed(x,y,query);
  Real reference=Modelica.Math.Vectors.interpolate(x,y,query);
  Real rate=der(value);
  Real singleton=BobLib.Utilities.Math.interpolateFixed({2},{7},query);
  Real singletonRate=der(singleton);
  Real knotRate=BobLib.Utilities.Math.interpolateFixed_der(x,y,0,6);
end Probe;
''')
    (tmp_path / "run.mos").write_text(f'''loadModel(Modelica,{{"4.1.0"}});
loadModel(VehicleInterfaces,{{"2.0.2"}});
loadFile("{root}/BobLib/package.mo");
loadFile("Probe.mo");
simulate(Probe,stopTime=1,numberOfIntervals=120,outputFormat="csv");
getErrorString();
''')
    result = subprocess.run([omc, "run.mos"], cwd=tmp_path, capture_output=True,
                            text=True, timeout=90, check=True)
    log = result.stdout + result.stderr
    assert "Error:" not in log and "LOG_ASSERT" not in log, log
    assert "The simulation finished successfully" in log, log
    with (tmp_path / "Probe_res.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) >= 121
    for raw in rows:
        row = {k: float(v) for k, v in raw.items()}
        assert row["value"] == pytest.approx(row["reference"], abs=1e-12)
        # The derivative at interior knots belongs to the right-hand interval.
        q = row["query"]
        if min(abs(q), abs(q-2)) > 1e-10:
            slope = -2 if q < 0 else 3 if q < 2 else -1
            assert row["rate"] == pytest.approx(6*slope, abs=1e-12)
        assert row["singleton"] == 7
        assert row["singletonRate"] == 0
        assert row["knotRate"] == 18
