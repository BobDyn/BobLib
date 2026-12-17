within BobLibTest.Drivelines.Internal;
model TestRigidShaft "Rigid transmission of torque and angular velocity"

  BobLib.Drivelines.Internal.RigidShaft dut annotation(Placement(transformation(extent = {{-10, -10}, {10, 10}})));

  Modelica.Mechanics.Rotational.Sources.ConstantTorque drive(tau_constant = 10) annotation(Placement(transformation(extent = {{-70, -10}, {-50, 10}})));

  Modelica.Mechanics.Rotational.Components.Inertia load(
    J = 2,
    phi(start = 0, fixed = true),
    w(start = 0, fixed = true)) annotation(Placement(transformation(extent = {{50, -10}, {70, 10}})));

equation
  connect(drive.flange, dut.flange_a) annotation(Line(points = {{-50, 0}, {-10, 0}}));
  connect(dut.flange_b, load.flange_a) annotation(Line(points = {{10, 0}, {50, 0}}));
  assert(abs(load.w-5*time)<1e-8, "Rigid shaft acceleration");
  assert(abs(dut.tau+10)<1e-8, "Rigid shaft torque uses the MSL flange_b sign");
  assert(abs(dut.flange_a.tau-10)<1e-8, "Applied torque enters flange_a");
  annotation(experiment(StopTime = 0.1));
end TestRigidShaft;
