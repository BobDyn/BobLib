"""Steering limiter latches load crossing and preserves its smooth stop."""

import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]


def test_load_feedback_latches_and_smoothly_stops_ramp(tmp_path):
    if not shutil.which("omc"):
        pytest.skip("OpenModelica required")
    source = (ROOT / "Tests/BobLibTest/Drivers/TestStandardDriver.mo").read_text()
    source = source.replace("within BobLibTest.Drivers;", "")
    source = source.replace("TestStandardDriver", "LoadLimiter")
    source = source.replace("driver(targetAy = 1, driveTorqueCapacity = 200)",
                            "driver(targetAy=1,driveTorqueCapacity=200,steerStart=0,handwheelRampStopDuration=0.2)")
    source = source.replace("Modelica.Blocks.Sources.Constant normalLoad_1(k = 1000)",
                            "Modelica.Blocks.Sources.RealExpression normalLoad_1(y="
                            "(if time<0.5 or time>0.9 then 400 else 150)+10*driver.handwheelRateCmd)")
    source = source.replace("  annotation(experiment", '''
  assert(noEvent(time <= 0.501 or driver.rampEnding), "Load crossing must latch the limiter");
  assert(noEvent(time <= 0.701 or abs(driver.handwheelRateCmd)<1e-10), "Smooth stop must finish");
  assert(noEvent(time <= 0.701 or abs(driver.handwheelRampCmd-0.084)<1e-7), "Integrated ramp area");
  annotation(experiment''')
    (tmp_path / "LoadLimiter.mo").write_text(source)
    (tmp_path / "run.mos").write_text(f'''loadModel(Modelica,{{"4.1.0"}});
loadModel(VehicleInterfaces,{{"2.0.2"}});
loadFile("{ROOT}/BobLib/package.mo");
loadFile("LoadLimiter.mo");
simulate(LoadLimiter,stopTime=1.2,numberOfIntervals=600,tolerance=1e-10);
getErrorString();
''')
    result = subprocess.run(["omc", "run.mos"], cwd=tmp_path, capture_output=True,
                            text=True, timeout=90, check=True)
    output = result.stdout + result.stderr
    (tmp_path / "omc.log").write_text(output)
    assert "Error:" not in output and "LOG_ASSERT" not in output, output
    assert "The simulation finished successfully" in output, output
