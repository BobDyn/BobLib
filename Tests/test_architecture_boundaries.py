from __future__ import annotations

import re
import shutil
import subprocess
from pathlib import Path

import pytest


def test_shared_assemblies_accept_an_axle_without_wishbone_members(tmp_path: Path) -> None:
    """Flatten the contract with a deliberately minimal axle, not a dynamics fixture."""
    omc = shutil.which("omc")
    if omc is None:
        pytest.skip("OpenModelica omc is not installed")
    root = Path(__file__).resolve().parents[1]
    fixture = tmp_path / "NeutralAxleContract.mo"
    fixture.write_text('''package NeutralAxleContract
  model Axle
    extends BobLib.Chassis.Suspension.Interfaces.AxleBase;
    Modelica.Blocks.Sources.Constant load(k=100);
    Modelica.Blocks.Sources.Constant springLength(k=0.3);
  equation
    connect(load.y, axleBus.leftNormalLoad);
    connect(load.y, axleBus.rightNormalLoad);
    connect(springLength.y, axleBus.leftSpringLength);
    connect(springLength.y, axleBus.rightSpringLength);
  end Axle;
  model Chassis
    inner VehicleInterfaces.Roads.FlatRoad road;
    extends BobLib.Chassis.BaseClasses.PartialChassis(
      redeclare Axle frAxleDW,
      redeclare Axle rrAxleDW,
      redeclare BobLib.Chassis.Body.FrameRigid spaceFrame(
        pFrame(frontReference={1,0,0}, rearReference={-1,0,0},
        baseMass(m=1000, rCM={0,0,0}, inertia=identity(3)),
        driverMass(m=0, rCM={0,0,0}, inertia=zeros(3,3)))));
    inner Modelica.Mechanics.MultiBody.World world;
  end Chassis;
  model Rig
    extends BobLib.Experiments.Standards.BaseClasses.PartialFourPostRig(
      redeclare Axle frAxleDW,
      redeclare Axle rrAxleDW,
      frontAxleReference={1,0,0}, rearAxleReference={-1,0,0},
      cpInitFL={1,1,0}, cpInitFR={1,-1,0},
      cpInitRL={-1,1,0}, cpInitRR={-1,-1,0});
  end Rig;
end NeutralAxleContract;
''')
    script = tmp_path / "check.mos"
    script.write_text(f'''loadModel(Modelica, {{"4.1.0"}});
loadModel(VehicleInterfaces, {{"2.0.2"}});
loadFile("{root}/BobLib/package.mo");
loadFile("{fixture}");
instantiateModel(NeutralAxleContract.Chassis);
instantiateModel(NeutralAxleContract.Rig);
getErrorString();
''')
    result = subprocess.run([omc, str(script)], text=True, capture_output=True, check=True)
    assert "Error:" not in result.stdout, result.stdout
    assert "class NeutralAxleContract.Chassis" in result.stdout
    assert "class NeutralAxleContract.Rig" in result.stdout
    assert "Wishbone" not in result.stdout


def test_vehicle_wrappers_accept_a_chassis_without_an_axle_assembly(tmp_path: Path) -> None:
    """Flatten a deliberately incomplete replacement to test the type boundary.

    The probe supplies declarations only. It is not a physical chassis or a
    simulation acceptance fixture. It must need neither wishbone initialization
    parameters nor the reference implementation's axle/body/joint components.
    """
    omc = shutil.which("omc")
    if omc is None:
        pytest.skip("OpenModelica omc is not installed")
    root = Path(__file__).resolve().parents[1]
    fixture = tmp_path / "IndependentChassisContract.mo"
    fixture.write_text('''package IndependentChassisContract
  model Chassis
    extends BobLib.Chassis.Interfaces.DynamicBase;
  end Chassis;
  model Sim
    extends BobLib.Experiments.Standards.VehicleSim(
      includeRotorEffects=true, headless=true, initialVel=17,
      redeclare Chassis chassis);
  end Sim;
  model FMI
    extends BobLib.Experiments.Standards.VehicleFMI(
      includeRotorEffects=true, headless=true, initialVel=17,
      redeclare Chassis chassis);
  end FMI;
end IndependentChassisContract;
''')
    script = tmp_path / "check.mos"
    script.write_text(f'''loadModel(Modelica, {{"4.1.0"}});
loadModel(VehicleInterfaces, {{"2.0.2"}});
loadFile("{root}/BobLib/package.mo");
loadFile("{fixture}");
writeFile("sim.flat",instantiateModel(IndependentChassisContract.Sim));
getErrorString();
writeFile("fmi.flat",instantiateModel(IndependentChassisContract.FMI));
getErrorString();
''')
    result = subprocess.run([omc, str(script)], cwd=tmp_path, text=True,
                            capture_output=True, check=True, timeout=180)
    (tmp_path / "check.log").write_text(result.stdout + result.stderr)
    assert "Error:" not in result.stdout + result.stderr, result.stdout + result.stderr
    for name in ("sim", "fmi"):
        flat = (tmp_path / f"{name}.flat").read_text()
        assert "chassis.bodyVelocity[1]" in flat
        assert "chassis.steeringWheel.phi" in flat
        assert "chassis.wheelHub_1.flange.tau" in flat
        assert "chassis.frAxleDW" not in flat
        assert "chassis.rrAxleDW" not in flat
        assert "chassis.spaceFrame" not in flat
        assert "chassis.cgFreeMotion" not in flat
        assert "chassis.initialFrontLeftLowerArmAngle" not in flat
        assert "chassis.frontLeftSpringLength" not in flat
        assert "chassis.pChassis" not in flat
        # Shared requirements remain attached to the replacement contract.
        for setting in ("includeRotorEffects", "headless", "usingMultiBodyDriveline"):
            assert re.search(rf"parameter Boolean chassis\.{setting} = true\b", flat)
        assert re.search(r"parameter Real initialVel\([^;]* = 17\b", flat)
        assert re.search(r"parameter Real chassis\.initialLongitudinalVelocity\([^;]* = initialVel\b", flat)
