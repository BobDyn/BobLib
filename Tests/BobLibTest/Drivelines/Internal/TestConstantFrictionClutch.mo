within BobLibTest.Drivelines.Internal;
model TestConstantFrictionClutch "Relocking with a nonlinear torque-dependent friction capacity"

  import Modelica.Units.SI;

  parameter SI.Inertia inertia = 0.02 "Inertia of each side of the clutch";
  parameter Real direction = 1 "Sign of initial slip and applied torque";

  BobLib.Drivelines.Internal.ConstantFrictionClutch dut(
    fn_max = 1, cgeo = 1, slidingFrictionRatio = 0.85, peak = 1/0.85)
    annotation(Placement(transformation(origin = {0, 0}, extent = {{-10, -10}, {10, 10}})));

  Modelica.Mechanics.Rotational.Components.Inertia left(
    J = inertia, w(start = 10, fixed = true), phi(start = 0, fixed = true))
    annotation(Placement(transformation(origin = {-40, 0}, extent = {{-10, -10}, {10, 10}})));

  Modelica.Mechanics.Rotational.Components.Inertia right(
    J = inertia, w(start = 10 + 0.1*direction, fixed = true), phi(start = 0, fixed = true))
    annotation(Placement(transformation(origin = {40, 0}, extent = {{-10, -10}, {10, 10}})));
  Modelica.Mechanics.Rotational.Sources.Torque leftLoad
    annotation(Placement(transformation(origin = {-80, 0}, extent = {{-10, -10}, {10, 10}})));
  Modelica.Mechanics.Rotational.Sources.Torque rightLoad
    annotation(Placement(transformation(origin = {80, 0}, extent = {{-10, -10}, {10, 10}}, rotation = 180)));

  Modelica.Blocks.Sources.RealExpression normalForce(y = 33 + 0.0001*dut.tau^2)
    annotation(Placement(transformation(origin = {-40, 40}, extent = {{-10, -10}, {10, 10}})));

  Modelica.Blocks.Sources.RealExpression leftTorque(y = -27.3*direction)
    annotation(Placement(transformation(origin = {-80, 40}, extent = {{-10, -10}, {10, 10}}, rotation = -90)));

  Modelica.Blocks.Sources.RealExpression rightTorque(y = 27.3*direction)
    annotation(Placement(transformation(origin = {80, 40}, extent = {{-10, -10}, {10, 10}}, rotation = -90)));

equation
  connect(leftLoad.flange, left.flange_a) annotation(Line(points = {{-70, 0}, {-50, 0}}));
  connect(left.flange_b, dut.flange_a) annotation(Line(points = {{-30, 0}, {-10, 0}}));
  connect(dut.flange_b, right.flange_a) annotation(Line(points = {{10, 0}, {30, 0}}));
  connect(right.flange_b, rightLoad.flange) annotation(Line(points = {{50, 0}, {70, 0}}));
  connect(normalForce.y, dut.f_normalized) annotation(Line(points = {{-29, 40}, {0, 40}, {0, 10}}, color = {0, 0, 127}));
  connect(leftTorque.y, leftLoad.tau) annotation(Line(points = {{-80, 29}, {-80, 20}, {-100, 20}, {-100, 0}, {-92, 0}}, color = {0, 0, 127}));
  connect(rightTorque.y, rightLoad.tau) annotation(Line(points = {{80, 29}, {80, 20}, {100, 20}, {100, 0}, {92, 0}}, color = {0, 0, 127}));
  assert(noEvent(abs(inertia*(left.w + right.w - 20 - 0.1*direction)) < 1e-6), "Clutch must conserve angular momentum");
  assert(noEvent(dut.lossPower >= -1e-6), "Clutch must not generate energy");
  assert(
    time < 0.3 or (dut.locked and abs(dut.w_rel) < 1e-7 and abs(dut.tau - 27.3*direction) < 1e-5),
    "Clutch must settle on the admissible sticking solution");
  annotation(experiment(StopTime = 0.4, Tolerance = 1e-8),
    Diagram(coordinateSystem(extent = {{-120, -60}, {120, 60}})));
end TestConstantFrictionClutch;
