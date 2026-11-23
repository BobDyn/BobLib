"""A loaded motor starts at the requested torque without changing its command law."""

import csv
import math
import shutil
import subprocess
from pathlib import Path

import pytest


def test_loaded_motor_torque_and_relaxation(tmp_path):
    omc = shutil.which("omc")
    if omc is None:
        pytest.skip("OpenModelica is required")
    root = Path(__file__).resolve().parents[1]
    (tmp_path / "LoadedMotor.mo").write_text("""model LoadedMotor
  extends BobLibTest.ElectricDrives.Internal.TestPowerLimitedMotor(
    motoringForward(initialTorque=10, pMotor(tau_tau=0.02)));
end LoadedMotor;
""")
    (tmp_path / "run.mos").write_text(f'''loadModel(Modelica, {{"4.1.0"}});
loadModel(VehicleInterfaces, {{"2.0.2"}});
loadFile("{root}/BobLib/package.mo");
loadFile("{root}/Tests/BobLibTest/package.mo");
loadFile("LoadedMotor.mo");
simulate(LoadedMotor,stopTime=0.01,numberOfIntervals=10,tolerance=1e-9,
  outputFormat="csv",variableFilter="motoringForward.(P_mech|w|tau_cmd)");
getErrorString();
''')
    result = subprocess.run(
        [omc, "run.mos"],
        cwd=tmp_path,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        timeout=90,
    )
    assert "The simulation finished successfully" in result.stdout, result.stdout
    with (tmp_path / "LoadedMotor_res.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    initial, final = rows[0], rows[-1]
    # The inherited rig prescribes a constant 100 rad/s shaft speed.
    assert float(initial["motoringForward.P_mech"]) / 100 == pytest.approx(10)
    target = float(final["motoringForward.tau_cmd"])
    assert target == pytest.approx(float(initial["motoringForward.tau_cmd"]))
    expected = target + (10 - target) * math.exp(-float(final["time"]) / 0.02)
    assert float(final["motoringForward.P_mech"]) / 100 == pytest.approx(expected, abs=1e-5)
