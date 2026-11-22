"""Horizontal path observables preserve the MBD reference frame explicitly."""
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]


def test_horizontal_path_motion_on_rolled_vehicle(tmp_path):
    if not shutil.which('omc'):
        pytest.skip('OpenModelica is required')
    (tmp_path / 'PathMotion.mo').write_text('''model PathMotion
  import Modelica.Mechanics.MultiBody.Frames;
  parameter Frames.Orientation R = Frames.planarRotation({1,0,0}, 0.3, 0)
    "Roll the sensor frame without changing the inertial trajectory";
  Real velocityBody[3] = Frames.resolve2(R, {10,0,0});
  Real accelerationBody[3] = Frames.resolve2(R, {2,10,5});
  Real angularVelocityBody[3] = Frames.resolve2(R, {0,0,1});
  Real speed; Real tangential; Real normal; Real curvature; Real course;
  Boolean valid;
  Real rightSpeed; Real rightTangential; Real rightNormal; Real rightCurvature; Real rightCourse;
  Boolean rightValid;
  Real lowSpeed; Real lowTangential; Real lowNormal; Real lowCurvature; Real lowCourse;
  Boolean lowValid;
equation
  (speed,tangential,normal,curvature,course,valid) =
    BobLib.Utilities.Mechanics.Functions.horizontalPathMotion(
      Frames.resolve1(R,velocityBody), Frames.resolve1(R,accelerationBody));
  (rightSpeed,rightTangential,rightNormal,rightCurvature,rightCourse,rightValid) =
    BobLib.Utilities.Mechanics.Functions.horizontalPathMotion({0,10,3},{10,2,50});
  (lowSpeed,lowTangential,lowNormal,lowCurvature,lowCourse,lowValid) =
    BobLib.Utilities.Mechanics.Functions.horizontalPathMotion({0,0,2},{10,0,0});
  assert(valid and abs(speed-10)<1e-10 and abs(tangential-2)<1e-10 and
    abs(normal-10)<1e-10 and abs(curvature-0.1)<1e-10 and abs(course-1)<1e-10,
    "Rolled sensor must recover inertial horizontal path quantities");
  assert(abs(angularVelocityBody[3]/speed-curvature)>0.001,
    "Body yaw divided by speed is only a planar approximation");
  assert(rightValid and abs(rightCurvature+0.1)<1e-10 and abs(rightTangential-2)<1e-10,
    "Heading rotation and vertical motion must not change the signed horizontal result");
  assert(not lowValid and lowSpeed==0 and lowCurvature==0,
    "Vertical speed alone cannot define a horizontal path tangent");
end PathMotion;
''')
    (tmp_path / 'run.mos').write_text(f'''loadModel(Modelica, {{"4.1.0"}});
loadModel(VehicleInterfaces, {{"2.0.2"}});
loadFile("{ROOT}/BobLib/package.mo");
loadFile("PathMotion.mo");
checkModel(BobLib.Experiments.Standards.VehicleSim);
getErrorString();
simulate(PathMotion,stopTime=0.01,numberOfIntervals=1,outputFormat="csv");
getErrorString();
''')
    result = subprocess.run(['omc', '--numProcs=1', 'run.mos'], cwd=tmp_path,
                            text=True, capture_output=True, timeout=180)
    output = result.stdout + result.stderr
    (tmp_path / 'omc.log').write_text(output)
    assert result.returncode == 0 and 'Error:' not in output, output
    assert 'The simulation finished successfully' in output, output
