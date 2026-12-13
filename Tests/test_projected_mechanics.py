"""Analytical mechanics checks independent of the suspension geometry."""

import csv
import math
import shutil
import subprocess
from pathlib import Path

import pytest


@pytest.fixture(scope="module")
def projection_rows(tmp_path_factory):
    omc = shutil.which("omc")
    if omc is None:
        pytest.skip("OpenModelica required")
    root = Path(__file__).resolve().parents[1]
    destination = tmp_path_factory.mktemp("projected_mechanics")
    # Translation plus pendulum rotation exercises mixed units and coupling.
    # The free body's speeds use its principal axes, with tensors and vectors
    # rotated into a separate inertial basis before calling the function.
    (destination / "ProjectionProbe.mo").write_text('''model ProjectionProbe
  Real theta=0.6*sin(2*time);
  Real speed=1.2*cos(2*time);
  Real cartMass[2,2];
  Real cartBias[2];
  Real cartForce[2];
  Real rotorMass[3,3];
  Real rotorBias[3];
  Real rotorForce[3];
  Real omega[3]={1+0.3*sin(time),-2+0.1*cos(2*time),0.5+0.2*sin(3*time)};
  parameter Modelica.Mechanics.MultiBody.Frames.Orientation orientation=
    Modelica.Mechanics.MultiBody.Frames.axesRotations(
      {1,2,3},{0.4,-0.7,0.8},zeros(3)) "Inertial to principal axes";
  parameter Real R[3,3]=transpose(orientation.T) "Principal axes to inertial axes";
equation
  (cartMass,cartBias,cartForce)=BobLib.Utilities.Mechanics.Functions.projectRigidBodies(
    {3,4},{diagonal({0.2,0.7,0.8}),zeros(3,3)},
    {[1,0.8*cos(theta);0,0;0,0.8*sin(theta)],[1,0;0,0;0,0]},
    {[0,0;0,-1;0,0],zeros(3,2)},{{0,-speed,0},zeros(3)},
    {{-0.8*sin(theta)*speed^2,0,0.8*cos(theta)*speed^2},zeros(3)},zeros(2,3),
    {{4,6,-3*9.81},{3,0,-4*9.81}},{{0,2,0},zeros(3)});
  (rotorMass,rotorBias,rotorForce)=BobLib.Utilities.Mechanics.Functions.projectRigidBodies(
    {2},{R*diagonal({2,3,5})*transpose(R)},zeros(1,3,3),{R},{R*omega},zeros(1,3),zeros(1,3),
    {{7,-4,9}},{R*{5,-3,2}});
end ProjectionProbe;
''')
    (destination / "run.mos").write_text(f'''loadModel(Modelica,{{"4.1.0"}});
loadModel(VehicleInterfaces,{{"2.0.2"}});
loadFile("{root}/BobLib/package.mo");
loadFile("ProjectionProbe.mo");getErrorString();
simulate(ProjectionProbe,stopTime=2,numberOfIntervals=200,outputFormat="csv",
  variableFilter="theta|speed|cart.*|rotor.*|omega.*");getErrorString();
''')
    result = subprocess.run([omc, "run.mos"], cwd=destination, capture_output=True,
                            text=True, timeout=120, check=True)
    output = result.stdout + result.stderr
    (destination / "omc.log").write_text(output)
    assert "Error:" not in output, output
    assert "LOG_ASSERT" not in output, output
    assert "The simulation finished successfully" in output, output
    with (destination / "ProjectionProbe_res.csv").open() as stream:
        rows = [{key: float(value) for key, value in row.items()}
                for row in csv.DictReader(stream)]
    assert len(rows) >= 201
    assert rows[-1]["time"] == pytest.approx(2)
    assert all(math.isfinite(value) for row in rows for value in row.values())
    return rows


def test_cart_pendulum_coupling_and_virtual_power(projection_rows):
    for row in projection_rows:
        q, w = row["theta"], row["speed"]
        c, s = math.cos(q), math.sin(q)
        expected = {
            "cartMass[1,1]": 7,
            "cartMass[1,2]": 2.4*c,
            "cartMass[2,1]": 2.4*c,
            "cartMass[2,2]": 3*0.8**2 + 0.7,
            "cartBias[1]": -2.4*s*w**2,
            "cartBias[2]": 0,
            "cartForce[1]": 7,
            "cartForce[2]": 3.2*c - 3*9.81*0.8*s - 2,
        }
        for name, value in expected.items():
            assert row[name] == pytest.approx(value, abs=2e-12, rel=2e-12), name
        # Power in physical and generalized coordinates, for arbitrary cart speed.
        v = 1.7
        physical_power = 4*(v+0.8*c*w) + 3*v - 3*9.81*0.8*s*w - 2*w
        generalized_power = row["cartForce[1]"]*v + row["cartForce[2]"]*w
        assert generalized_power == pytest.approx(physical_power, abs=2e-12)


def test_asymmetric_rotor_euler_equations_in_rotated_basis(projection_rows):
    for row in projection_rows:
        wx, wy, wz = (row[f"omega[{i}]"] for i in (1, 2, 3))
        # Euler's principal-axis equations provide an independent closed form.
        for i, (inertia, bias, torque) in enumerate(
            zip((2, 3, 5), (2*wy*wz, -3*wz*wx, wx*wy), (5, -3, 2), strict=True), 1
        ):
            assert row[f"rotorBias[{i}]"] == pytest.approx(bias, abs=2e-12)
            assert row[f"rotorForce[{i}]"] == pytest.approx(torque, abs=2e-12)
            for j in (1, 2, 3):
                expected = inertia if i == j else 0
                assert row[f"rotorMass[{i},{j}]"] == pytest.approx(expected, abs=2e-12)
