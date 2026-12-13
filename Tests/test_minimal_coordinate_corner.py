"""Compare projected corner mechanics with the independently assembled MBD reference."""

import csv
import json
import math
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
FIXTURE = "BobLibTest.Chassis.Internal.MinimalCoordinates.TestFixedBaseCorner"


def simulate(tmp_path, modifiers, fixture=FIXTURE):
    """Compile and simulate a matched pair, retaining compiler logs and CSV output.

    Parameters
    ----------
    tmp_path : pathlib.Path
        Isolated compiler and simulation directory.
    modifiers : str
        Literal Modelica modifications on the comparison fixture.

    Returns
    -------
    list[dict[str, float]]
        Sampled comparison signals.
    """
    if not shutil.which("omc"):
        pytest.skip("OpenModelica required for dynamic equivalence")
    (tmp_path / "CornerCase.mo").write_text(
        f"model CornerCase\n  extends {fixture}({modifiers});\nend CornerCase;\n"
    )
    (tmp_path / "run.mos").write_text(f'''loadModel(Modelica,{{"4.1.0"}});
loadModel(VehicleInterfaces,{{"2.0.2"}});
loadFile("{ROOT}/BobLib/package.mo");
loadFile("{ROOT}/Tests/BobLibTest/package.mo");
loadFile("CornerCase.mo");getErrorString();
setCommandLineOptions("--generateDynamicJacobian=none -d=-NLSanalyticJacobian,-LSanalyticJacobian");
simulate(CornerCase,stopTime=1,numberOfIntervals=500,tolerance=1e-9,outputFormat="csv",
  simflags="-nlssMinSize=10000 -nlssMaxDensity=0 -lssMinSize=10000 -lssMaxDensity=0",
  variableFilter=".*Error.*|energyBalance|candidate.effectiveInertia|candidate.q|candidate.w");
getErrorString();
''')
    result = subprocess.run(
        ["omc", "run.mos"], cwd=tmp_path, text=True, capture_output=True,
        timeout=180, check=True,
    )
    output = result.stdout + result.stderr
    (tmp_path / "omc.log").write_text(output)
    assert "Error:" not in output, output
    assert "LOG_ASSERT" not in output, output
    assert "The simulation finished successfully" in output, output
    with (tmp_path / "CornerCase_res.csv").open() as stream:
        rows = [{key: float(value) for key, value in row.items()} for row in csv.DictReader(stream)]
    assert len(rows) >= 501
    assert rows[-1]["time"] == pytest.approx(1)
    assert all(math.isfinite(value) for row in rows for value in row.values())
    return rows


@pytest.mark.parametrize("rear,side", [(False, 1), (False, -1), (True, 1), (True, -1)])
def test_prescribed_corner_pose_inertia_and_chassis_reactions(tmp_path, rear, side):
    rows = simulate(tmp_path, f"rear={str(rear).lower()},side={side}")
    maxima = {}
    for key in rows[0]:
        if "Error" in key:
            maxima[key] = max(abs(row[key]) for row in rows)
            # SI units: m, rad, rad/s, J, N and N.m. Algebraic inverse dynamics
            # should agree tightly without trajectory integration differences.
            assert maxima[key] < 2e-7, (key, maxima[key])
    assert max(abs(row["energyBalance"]) for row in rows) < 3e-6
    assert min(row["candidate.effectiveInertia"] for row in rows) > 0
    (tmp_path / "comparison.json").write_text(json.dumps(maxima, indent=2) + "\n")


@pytest.mark.parametrize("rear", [False, True])
def test_independently_integrated_corner_responses(tmp_path, rear):
    rows = simulate(tmp_path, f"rear={str(rear).lower()},prescribed=false")
    limits = {
        "coordinateError": 2e-7, "speedError": 2e-6, "wheelError": 2e-7,
        "rotationError": 2e-6, "torqueError": 3e-5, "forceError": 2e-4,
        "momentError": 2e-4, "energyError": 2e-6,
    }
    for prefix, limit in limits.items():
        values = [abs(row[key]) for row in rows for key in row if key.startswith(prefix)]
        assert values, prefix
        assert max(values) < limit, (prefix, max(values), limit)
    assert max(abs(row["energyBalance"]) for row in rows) < 3e-6
    assert max(abs(row["candidate.q"]) for row in rows) > 0.005
    metadata = ET.parse(tmp_path / "CornerCase_init.xml").getroot()
    # Two mechanical states per corner, plus work and constant initial energy.
    assert int(metadata.attrib["numberOfContinuousStates"]) == 6


def test_static_loaded_corner(tmp_path):
    rows = simulate(tmp_path, "motionScale=0")
    for key in rows[0]:
        if "Error" in key:
            assert max(abs(row[key]) for row in rows) < 2e-7, key


def test_perturbed_mass_and_inertia_calibration(tmp_path):
    # Independent masses, CGs and off-diagonal inertias exercise all four bodies.
    # Both formulations consume the same changed physical records.
    rows = simulate(tmp_path, '''pMasses(
      lcaMass(m=2.1,rCM={0.75,0.35,0.21},inertia=[0.013,0.001,0.002;0.001,0.021,-0.001;0.002,-0.001,0.025]),
      ucaMass(m=1.4,rCM={0.73,0.36,0.34},inertia=diagonal({0.01,0.02,0.025})),
      unsprungMass(m=11,rCM={0.74,0.6,0.24},inertia=diagonal({0.12,0.2,0.15})),
      tieMass(m=0.8,rCM={0.7,0.45,0.3},inertia=diagonal({0.004,0.008,0.009})))''')
    for key in rows[0]:
        if "Error" in key:
            assert max(abs(row[key]) for row in rows) < 2e-7, key
    assert max(abs(row["energyBalance"]) for row in rows) < 3e-6


def test_standalone_corner_has_no_nonlinear_acceleration_system(tmp_path):
    """Inspect generated mechanics independently of the constrained reference."""
    if not shutil.which("omc"):
        pytest.skip("OpenModelica required for generated equation inspection")
    (tmp_path / "Standalone.mo").write_text('''model Standalone
  parameter BobLib.Records.VehicleDefn.EVBatInvMotDiff_DWBCStabar_DWBCStabarRecord pVehicle;
  BobLib.Chassis.Internal.MinimalCoordinates.FixedBaseCorner corner(
    pGeometry=pVehicle.chassis.frontAxle.geometry,pMasses=pVehicle.chassis.frontAxle.masses,
    rack=pVehicle.chassis.frontAxle.steering.leftPickup,q(start=0,fixed=true),w(start=0,fixed=true));
  Modelica.Mechanics.Rotational.Sources.Torque drive;
equation
  connect(drive.flange,corner.axis);
  drive.tau=-100*corner.q-2*corner.w+3*sin(5*time);
  corner.force={20*sin(3*time),-15*cos(5*time),30*sin(4*time)};
  corner.moment={2*cos(2*time),3*sin(7*time),-cos(4*time)};
end Standalone;
''')
    (tmp_path / "run.mos").write_text(f'''loadModel(Modelica,{{"4.1.0"}});
loadModel(VehicleInterfaces,{{"2.0.2"}});
loadFile("{ROOT}/BobLib/package.mo");loadFile("Standalone.mo");getErrorString();
simulate(Standalone,stopTime=1,numberOfIntervals=500,tolerance=1e-9,outputFormat="csv",
  simflags="-nlssMinSize=10000 -nlssMaxDensity=0 -lssMinSize=10000 -lssMaxDensity=0",
  variableFilter="corner.q|corner.w|corner.effectiveInertia");getErrorString();
''')
    result = subprocess.run(
        ["omc", "run.mos"], cwd=tmp_path, text=True, capture_output=True,
        timeout=180, check=True,
    )
    output = result.stdout + result.stderr
    (tmp_path / "omc.log").write_text(output)
    assert "Error:" not in output, output
    assert "LOG_ASSERT" not in output, output
    assert "The simulation finished successfully" in output, output
    metadata = ET.parse(tmp_path / "Standalone_init.xml").getroot()
    assert int(metadata.attrib["numberOfContinuousStates"]) == 2
    equations = json.loads((tmp_path / "Standalone_info.json").read_text())["equations"]
    nonlinear = [row for row in equations if row.get("display") == "non-linear"]
    assert not nonlinear, nonlinear
    with (tmp_path / "Standalone_res.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    assert float(rows[-1]["time"]) == pytest.approx(1)
    assert all(math.isfinite(float(value)) for row in rows for value in row.values())
