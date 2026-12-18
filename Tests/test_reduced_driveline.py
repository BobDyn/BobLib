"""Physical and integration checks for rigid shafts and sampled axle dynamics."""
import pytest
from test_brake_placement import run_model


@pytest.mark.parametrize('fixture', ['TestRigidShaft', 'TestSampledAxleDynamics'])
def test_component_fixtures(tmp_path, fixture):
    run_model(tmp_path, f'simulate(BobLibTest.Drivelines.Internal.{fixture}, stopTime=0.02);')


@pytest.mark.parametrize('kind', ['Open', 'ClutchLSD', 'TorqueBiasing', 'Locked'])
def test_rigid_driveline_adapter(tmp_path, kind):
    locked = kind == 'Locked'
    model = tmp_path/'RigidAdapter.mo'
    model.write_text(f'''model RigidAdapter
  extends BobLibTest.Drivelines.TestRearFinalDriveDifferential(
    dut(rigidHalfshafts=true,differentialArchitecture=BobLib.Drivelines.Types.DifferentialArchitecture.{kind}),
    right(phi(fixed={str(not locked).lower()}),w(fixed={str(not locked).lower()})));
end RigidAdapter;
''')
    run_model(tmp_path, f'loadFile("{model}"); simulate(RigidAdapter, stopTime=0.1);')


def test_sampled_axle_momentum_energy_and_friction(tmp_path):
    model = tmp_path/'AxlePhysics.mo'
    model.write_text('''model AxlePhysics
  import D = BobLib.Drivelines.Internal;
  parameter BobLib.Records.VehicleRecord.Drivelines.RearFinalDriveDifferentialRecord p(
    inputRatio=3,inputInertia=0.4,halfshaft(inertia=0.1),differential(slidingFrictionRatio=0.85)) "Test calibration";
  Real M[2,2];
  Real w[2];
  Real v[2];
  Real t[2];
  Real f[3];
  Real c[3];
  Real slip[3];
  Real cap;
  Real ratio;
  Real kineticChange;
  Real work;
algorithm
  when initial() then
  M := D.reflectedAxleInertia(p,{1,2},0.2);
  assert(abs(M[1,2]-0.55)<1e-12 and abs(M[1,1]-1.65)<1e-12 and abs(M[2,2]-2.65)<1e-12,"Reflected inertia cross coupling");
  (v,f) := D.advanceAxle(identity(2),{0,0},{110,90},{0,0,20},0.85,false,0.01);
  assert(max(abs(v-{1,1}))<1e-10 and abs(f[3]-10)<1e-10,"Static differential locking");
  (v,f) := D.advanceAxle(identity(2),{0,0},{200,0},{0,0,20},0.85,false,0.01);
  assert(max(abs(v-{1.83,0.17}))<1e-10 and abs(f[3]-17)<1e-10,"Differential breakaway and sliding ratio");
  (v,f) := D.advanceAxle(identity(2),{0.01,-0.01},{0,0},{20,20,0},1,false,0.01);
  assert(max(abs(v))<1e-10,"Brakes stop without reversing the wheels");
  (v,f) := D.advanceAxle(identity(2),{0,0},{10,-10},{20,20,0},1,false,0.01);
  assert(max(abs(v))<1e-10,"Brakes hold at rest under load");
  (v,f) := D.advanceAxle(identity(2),{0,0},{0,0},{100,100,20},0.85,false,0.01);
  assert(max(abs(v))<1e-10 and max(abs(f))<1e-10,"Redundant sticking constraints must not introduce internal preload");
  (cap,ratio) := D.differentialCapacity(p.differential,BobLib.Drivelines.Types.DifferentialArchitecture.ClutchLSD,200);
  assert(abs(cap-55)<1e-12 and abs(ratio-0.85)<1e-12,"Clutch capacity calibration");
  (cap,ratio) := D.differentialCapacity(p.differential,BobLib.Drivelines.Types.DifferentialArchitecture.ClutchLSD,-200);
  assert(abs(cap-35)<1e-12,"Coast calibration");
  (cap,ratio) := D.differentialCapacity(p.differential,BobLib.Drivelines.Types.DifferentialArchitecture.TorqueBiasing,200);
  assert(abs(cap-50)<1e-12,"Torque bias ratio calibration");
  for k in 1:1200 loop
    w := {20*sin(k*0.731),20*cos(k*0.317)};
    t := {300*sin(k*0.571),300*cos(k*0.113)};
    c := {100*(1+sin(k*0.311)),100*(1+cos(k*0.419)),50*(1+sin(k*0.173))};
    if mod(k,7)==0 then
      w := zeros(2);
    end if;
    (v,f) := D.advanceAxle(M,w,t,c,0.85,mod(k,3)==0,0.001);
    assert(max(abs(M*(v-w)/0.001-t+{f[1]+f[3],f[2]-f[3]}))<1e-7,"Angular momentum balance");
    assert(max(abs(f[1:2])-c[1:2])<1e-7,"Brake capacities");
    slip := {v[1],v[2],v[1]-v[2]};
    assert(min(f .* slip)>-1e-7,"Passive friction");
    kineticChange := (v*M*v-w*M*w)/2;
    work := 0.001*(t*v-f*slip);
    assert(kineticChange<=work+1e-7,"Discrete energy balance");
    if mod(k,3)==0 then
      assert(abs(v[1]-v[2])<1e-10,"Spool speed constraint");
    else
      assert(abs(f[3])<=c[3]+1e-7,"Differential capacity");
      assert(abs(slip[3])<1e-8 or abs(abs(f[3])-0.85*c[3])<1e-7,"Sliding capacity");
    end if;
  end for;
  end when;
end AxlePhysics;
''')
    run_model(tmp_path, f'loadFile("{model}"); simulate(AxlePhysics, stopTime=0);')


@pytest.mark.parametrize('kind', ['Open', 'ClutchLSD', 'TorqueBiasing', 'Locked'])
def test_sampled_matches_continuous_rigid_axle(tmp_path, kind):
    model = tmp_path/'AxleComparison.mo'
    model.write_text(f'''model AxleComparison
  parameter BobLib.Records.VehicleRecord.Drivelines.RearFinalDriveDifferentialRecord p(inputRatio=1) "Shared calibration";
  inner Modelica.Mechanics.MultiBody.World world;
  BobLib.Drivelines.RearFinalDriveDifferential continuousAxle(pDriveline=p,rigidHalfshafts=true,
    differentialArchitecture=BobLib.Drivelines.Types.DifferentialArchitecture.{kind});
  BobLib.Drivelines.Internal.SampledAxleDynamics discreteAxle(pDriveline=p,samplePeriod=0.001,
    initialSpeed={{10,10}},differentialArchitecture=BobLib.Drivelines.Types.DifferentialArchitecture.{kind});
  Modelica.Mechanics.Rotational.Sources.ConstantTorque drive(tau_constant=100);
  Modelica.Mechanics.Rotational.Sources.Torque leftLoad,rightLoad;
  Modelica.Mechanics.Rotational.Components.Inertia left(J=1,phi(start=0,fixed=true),w(start=10,fixed=true));
  Modelica.Mechanics.Rotational.Components.Inertia right(J=1,phi(start=0,fixed={str(kind != 'Locked').lower()}),w(start=10,fixed={str(kind != 'Locked').lower()}));
equation
  connect(drive.flange,continuousAxle.transmissionFlange.flange);
  connect(left.flange_a,continuousAxle.wheelHub_3.flange);
  connect(right.flange_a,continuousAxle.wheelHub_4.flange);
  connect(leftLoad.flange,left.flange_b);
  connect(rightLoad.flange,right.flange_b);
  leftLoad.tau=if time<0.05 then -50 else -90;
  rightLoad.tau=-100-leftLoad.tau;
  discreteAxle.inputTorque=100;
  discreteAxle.roadTorque={{leftLoad.tau,rightLoad.tau}};
  discreteAxle.brakeCapacity=zeros(2);
  assert(max(abs(discreteAxle.speed-{{left.w,right.w}}))<0.09,"Sampled and continuous rigid axle speed correlation");
end AxleComparison;
''')
    run_model(tmp_path, f'loadFile("{model}"); simulate(AxleComparison, stopTime=0.2, tolerance=1e-9);')


@pytest.mark.parametrize('rotors', [False, True])
def test_rigid_shaft_retains_inboard_brake_and_axis_reaction(tmp_path, rotors):
    model = tmp_path/'MountedShaft.mo'
    model.write_text(f'''model MountedShaft
  inner Modelica.Mechanics.MultiBody.World world(driveTrainMechanics3D=true);
  BobLib.Drivelines.Internal.Halfshaft shaft(rigid=true,useWheelFrame=true,useMount=true,
    useInboardBrake=true,includeRotorEffects={str(rotors).lower()},pHalfshaft(inertia=0.2));
  Modelica.Mechanics.MultiBody.Parts.FixedRotation upright(n={{1,0,0}},angle=20);
  Modelica.Mechanics.Rotational.Components.Inertia wheel(J=1,phi(start=0,fixed=true),w(start=10,fixed=true));
  Modelica.Mechanics.Rotational.Sources.ConstantTorque drive(tau_constant=12),brake(tau_constant=-6);
  Real expected[3];
equation
  connect(world.frame_b,shaft.mount);
  connect(world.frame_b,upright.frame_a);
  connect(upright.frame_b,shaft.wheelFrame);
  connect(drive.flange,shaft.flange_a);
  connect(brake.flange,shaft.brake);
  connect(wheel.flange_a,shaft.flange_b);
  expected=shaft.transport.inboard.tau*({{0,1,0}}-Modelica.Mechanics.MultiBody.Frames.resolve2(shaft.mount.R,shaft.transport.spinAxisWorld));
  assert(abs(der(wheel.w)-5)<1e-8,"Inboard braking and retained rotor inertia");
  assert(max(abs(shaft.transport.axisReaction.torque-expected))<1e-8,"Spatial axis reaction retained");
  assert(abs(shaft.transport.inboard.tau+shaft.transport.outboard.tau)<1e-8,"Transport torque balance");
end MountedShaft;
''')
    run_model(tmp_path, f'loadFile("{model}"); simulate(MountedShaft, stopTime=0.02);')
