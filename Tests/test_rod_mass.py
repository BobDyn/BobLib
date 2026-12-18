"""Rod mass must load both pickups without adding a free articulation."""
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('origin', [0, 43, -1000])
@pytest.mark.parametrize('dae', [False, True], ids=['ode', 'dae'])
def test_rod_mass_reactions_and_inertia(tmp_path, origin, dae):
    """Preserve support loads and rotational inertia under world translation."""
    if not shutil.which('omc'):
        pytest.skip('OpenModelica required')
    (tmp_path/'MassCases.mo').write_text('''package MassCases
  model Static
    inner Modelica.Mechanics.MultiBody.World world(n={0,0,-1},g=10,enableAnimation=false);
    Modelica.Mechanics.MultiBody.Parts.Fixed left(r={X_ORIGIN,0,0});
    Modelica.Mechanics.MultiBody.Parts.Fixed rightBase(r={X_ORIGIN,0,0});
    Modelica.Mechanics.MultiBody.Joints.Prismatic right(n={1,0,0},s(start=1));
    BobLib.Chassis.Suspension.Components.Rod rod(r_a={0,0,0},r_b={1,0,0},
      n1_a={0,1,0},useMass=true,pRod(m=2,rCM={0.4,0,0},inertia=diagonal({0.1,0.2,0.3})),
      linkDiameter=0.02,jointDiameter=0.03);
  equation
    connect(left.frame_b,rod.frame_a);
    connect(rightBase.frame_b,right.frame_a);
    connect(right.frame_b,rod.frame_b);
    assert(abs(left.frame_b.f[3]+12)<1e-8,"Inboard pickup carries 60 percent of rod weight");
    assert(abs(rightBase.frame_b.f[3]+8)<1e-8,"Outboard pickup carries 40 percent of rod weight");
  end Static;
  model Rotating
    inner Modelica.Mechanics.MultiBody.World world(g=0,enableAnimation=false);
    Modelica.Mechanics.MultiBody.Parts.Fixed base(r={X_ORIGIN,0,0});
    Modelica.Mechanics.MultiBody.Joints.Revolute pivot(n={0,1,0},useAxisFlange=true);
    Modelica.Mechanics.Rotational.Sources.Position drive(exact=true,phi_ref=0.5*time*time);
    Modelica.Mechanics.MultiBody.Joints.Prismatic right(n={1,0,0},s(start=1));
    BobLib.Chassis.Suspension.Components.Rod rod(r_a={0,0,0},r_b={1,0,0},
      n1_a={0,1,0},useMass=true,pRod(m=2,rCM={0.4,0,0},inertia=diagonal({0.1,0.2,0.3})),
      linkDiameter=0.02,jointDiameter=0.03);
  equation
    connect(base.frame_b,pivot.frame_a);
    connect(drive.flange,pivot.axis);
    connect(pivot.frame_b,rod.frame_a);
    connect(pivot.frame_b,right.frame_a);
    connect(right.frame_b,rod.frame_b);
    assert(abs(drive.flange.tau+0.52)<1e-8,"Drive sees CG inertia plus parallel-axis contribution");
  end Rotating;
end MassCases;
'''.replace('X_ORIGIN', str(origin)))
    flags = '--numProcs=2 --daeMode --generateDynamicJacobian=numeric' if dae else '--numProcs=2'
    solver = 'ida' if dae else 'dassl'
    (tmp_path/'run.mos').write_text(f'''loadModel(Modelica,{{"4.1.0"}});
loadModel(VehicleInterfaces,{{"2.0.2"}});
loadFile("{ROOT}/BobLib/package.mo");loadFile("MassCases.mo");
setCommandLineOptions("{flags}");
simulate(MassCases.Static,stopTime=0.1,tolerance=1e-9,method="{solver}");getErrorString();
simulate(MassCases.Rotating,stopTime=0.1,tolerance=1e-9,method="{solver}");getErrorString();
''')
    result=subprocess.run(['omc','run.mos'],cwd=tmp_path,text=True,capture_output=True,timeout=120,check=True)
    output=result.stdout+result.stderr
    (tmp_path/'omc.log').write_text(output)
    assert 'Error:' not in output,output
    assert 'LOG_ASSERT' not in output,output
    assert output.count('The simulation finished successfully')==2,output
    for case in ('Static', 'Rotating'):
        metadata = ET.parse(tmp_path / f'MassCases.{case}_init.xml').getroot()
        assert int(metadata.attrib['numberOfContinuousStates']) == 0


@pytest.mark.parametrize('origin', [43, -1000])
@pytest.mark.parametrize('dae', [False, True], ids=['ode', 'dae'])
def test_axle_linkage_constraints_under_translation(tmp_path, origin, dae):
    """Rigid linkages conserve length and power away from the world origin."""
    if not shutil.which('omc'):
        pytest.skip('OpenModelica required')
    (tmp_path / 'TranslatedAxle.mo').write_text(f'''model TranslatedAxle
  extends BobLibTest.Chassis.Suspension.TestDoubleWishboneBellcrankStabar(
    worldOffset={{{origin},0,0}}, headless=true);
end TranslatedAxle;
''')
    flags = '--numProcs=2 --ignoreCommandLineOptionsAnnotation=true --ignoreSimulationFlagsAnnotation=true'
    if dae:
        flags += ' --daeMode --generateDynamicJacobian=numeric'
    solver = 'ida' if dae else 'dassl'
    # Use the stock dense IDA Jacobian to isolate joint mechanics from the
    # OpenModelica 1.27 sparse finite-difference nominal-step defect.
    simflags = '-idaLS=dense' if dae else ''
    # At kilometre-scale offsets a tighter IDA error target causes excessive
    # steps with the numeric Jacobian. The fixture checks length (1e-8 m)
    # and power (1e-6 W) independently at both offsets and in both modes.
    tolerance = '1e-8' if dae else '1e-9'
    (tmp_path / 'run.mos').write_text(f'''loadModel(Modelica,{{"4.1.0"}});
loadModel(VehicleInterfaces,{{"2.0.2"}});
loadFile("{ROOT}/BobLib/package.mo");
loadFile("{ROOT}/Tests/BobLibTest/package.mo");
loadFile("TranslatedAxle.mo");
setCommandLineOptions("{flags}");
simulate(TranslatedAxle,stopTime=3,tolerance={tolerance},method="{solver}",simflags="{simflags}");
getErrorString();
''')
    result = subprocess.run(['omc', 'run.mos'], cwd=tmp_path, text=True,
                            capture_output=True, timeout=180, check=True)
    output = result.stdout + result.stderr
    (tmp_path / 'omc.log').write_text(output)
    assert 'Error:' not in output, output
    assert 'LOG_ASSERT' not in output, output
    assert 'The simulation finished successfully' in output, output
