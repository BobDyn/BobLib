"""Compare fitted Modelica actuation against the original MultiBody mechanisms."""

import csv
import shutil
import subprocess
from pathlib import Path

import pytest


@pytest.mark.parametrize("rear", [False, True])
def test_fitted_actuation_against_multibody(tmp_path, rear):
    omc = shutil.which("omc")
    if omc is None:
        pytest.skip("OpenModelica required")
    root = Path(__file__).resolve().parents[1]
    (tmp_path/"Probe.mo").write_text(
        "model Probe\n  extends RealTimeActuationReference.Probe(rear="
        + str(rear).lower()+");\nend Probe;\n")
    (tmp_path/"run.mos").write_text(f'''loadModel(Modelica,{{"4.1.0"}});
loadModel(VehicleInterfaces,{{"2.0.2"}});
loadFile("{root}/BobLib/package.mo");
loadFile("{root}/Tools/lite/models/RealTimeActuation.mo");
loadFile("{root}/Tools/lite/models/RealTimeActuationReference.mo");
loadFile("Probe.mo");
simulate(Probe,stopTime=1,numberOfIntervals=1000,tolerance=1e-10,
  outputFormat="csv",variableFilter="time|.*Error|referencePower|fittedPower");
getErrorString();
''')
    result = subprocess.run([omc,"run.mos"],cwd=tmp_path,capture_output=True,
                            text=True,timeout=120,check=True)
    log = result.stdout+result.stderr
    (tmp_path/"run.log").write_text(log)
    assert "Error:" not in log and "LOG_ASSERT" not in log, log[-12000:]
    assert "The simulation finished successfully" in log, log[-12000:]
    with (tmp_path/"Probe_res.csv").open() as stream:
        rows = [{key: float(value) for key,value in row.items()}
                for row in csv.DictReader(stream)]
    assert len(rows)>=1001 and abs(rows[-1]["time"]-1)<1e-12
    limits = {"leftLengthError":1e-8,"rightLengthError":1e-8,
              "twistError":1e-7,"leftTorqueError":1e-3,"rightTorqueError":1e-3}
    errors = {key:max(abs(row[key]) for row in rows) for key in limits}
    for key,limit in limits.items():
        assert errors[key]<limit, errors
    assert max(abs(row["referencePower"]-row["fittedPower"]) for row in rows)<1e-3
