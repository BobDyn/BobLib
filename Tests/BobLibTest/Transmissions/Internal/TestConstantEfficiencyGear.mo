within BobLibTest.Transmissions.Internal;

model TestConstantEfficiencyGear "Bidirectional mesh loss and housing reaction"

  BobLib.Transmissions.Internal.ConstantEfficiencyGear dut(
    ratio = 3, efficiency = 0.9, useSupport = true) annotation(
    Placement(transformation(origin = {0, 0}, extent = {{-10, -10}, {10, 10}})));

  Modelica.Mechanics.Rotational.Sources.Speed speed(exact = true, w_ref = 30)
    annotation(Placement(transformation(origin = {-60, 0}, extent = {{-10, -10}, {10, 10}})));

  Modelica.Mechanics.Rotational.Sources.Torque load(
    tau = if time < 0.05 then -9 else 10) annotation(
    Placement(transformation(origin = {60, 0}, extent = {{-10, -10}, {10, 10}}, rotation = 180)));
  Modelica.Mechanics.Rotational.Components.Fixed housing annotation(
    Placement(transformation(origin = {0, -40}, extent = {{-10, -10}, {10, 10}})));

equation
  connect(speed.flange, dut.flange_a) annotation(Line(points = {{-50, 0}, {-10, 0}}, color = {0, 0, 0}));
  connect(dut.flange_b, load.flange) annotation(Line(points = {{10, 0}, {50, 0}}, color = {0, 0, 0}));
  connect(dut.support, housing.flange) annotation(Line(points = {{0, -10}, {0, -40}}, color = {0, 0, 0}));
  assert(abs(dut.flange_a.phi - 3*dut.flange_b.phi) < 1e-8, "Gear ratio");
  assert(abs(dut.lossPower - 10) < 1e-8, "Mesh loss in either power direction");
  assert(abs(dut.flange_a.tau + dut.flange_b.tau + dut.support.tau) < 1e-8, "Housing reaction");
  annotation(experiment(StopTime = 0.1, Tolerance = 1e-6),
    Diagram(coordinateSystem(extent = {{-100, -60}, {100, 40}}, preserveAspectRatio = true)));
end TestConstantEfficiencyGear;
