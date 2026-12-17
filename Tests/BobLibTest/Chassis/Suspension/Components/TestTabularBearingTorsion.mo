within BobLibTest.Chassis.Suspension.Components;

model TestTabularBearingTorsion

  BobLib.Chassis.Suspension.Components.TabularBearingTorsion dut(
    table = [-0.005, -5; 0, 0; 0.005, 10]) annotation(Placement(transformation(origin = {0, 0}, extent = {{-10, -10}, {10, 10}})));
  Modelica.Mechanics.Rotational.Components.Fixed fixed annotation(Placement(transformation(origin = {-60, 0}, extent = {{-10, -10}, {10, 10}})));

  Modelica.Mechanics.Rotational.Sources.Position motion(
    exact = true,
    phi_ref = 0.01*sin(100*time)) annotation(Placement(transformation(origin = {60, 0}, extent = {{-10, -10}, {10, 10}}, rotation = 180)));

equation
  connect(fixed.flange, dut.flange_a) annotation(Line(points = {{-60, 0}, {-10, 0}}, color = {0, 0, 0}));
  connect(dut.flange_b, motion.flange) annotation(Line(points = {{10, 0}, {50, 0}}, color = {0, 0, 0}));
  assert(abs(dut.flange_a.tau + dut.flange_b.tau) < 1e-8, "Equal and opposite bearing reactions");
  assert(
    abs(dut.flange_b.tau - (if sin(100*time) >= 0 then 20 else 10)*sin(100*time)) < 1e-6,
    "Signed asymmetric bearing load inside and beyond the table");
  annotation(experiment(StopTime = 0.1, Tolerance = 1e-6),
    Diagram(coordinateSystem(extent = {{-100, -40}, {100, 40}}, preserveAspectRatio = true)));
end TestTabularBearingTorsion;
