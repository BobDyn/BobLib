within BobLibTest.Chassis.Suspension.Components.FittedActuation;
model TestStabilizer "Prescribed coordinate sweep of fitted stabilizer actuation"

  parameter BobLib.Records.VehicleDefn.EVBatInvMotDiff_DWBCStabar_DWBCStabarRecord pVehicle "Vehicle providing front axle calibration";

  BobLib.Chassis.Suspension.Components.FittedActuation.Stabilizer actuation(pAxle = pVehicle.chassis.frontAxle)
    annotation(Placement(transformation(extent = {{-20, -20}, {20, 20}})));

  Modelica.Mechanics.Rotational.Sources.Position left(exact = true)
    annotation(Placement(transformation(origin = {-60, 0}, extent = {{-10, -10}, {10, 10}})));

  Modelica.Mechanics.Rotational.Sources.Position right(exact = true)
    annotation(Placement(transformation(origin = {60, 0}, extent = {{-10, -10}, {10, 10}}, rotation = 180)));

equation
  left.phi_ref = 0.03*sin(time);
  right.phi_ref = -0.02*sin(time);
  connect(left.flange, actuation.left) annotation(Line(points = {{-50, 0}, {-20, 0}}));
  connect(right.flange, actuation.right) annotation(Line(points = {{50, 0}, {20, 0}}));
  assert(actuation.leftDamperForce*actuation.leftDamperVelocity>=-1e-8, "Left damper must remain passive");
  assert(actuation.rightDamperForce*actuation.rightDamperVelocity>=-1e-8, "Right damper must remain passive");
  annotation(experiment(StopTime = 1, Tolerance = 1e-9), Diagram(coordinateSystem(extent = {{-100, -100}, {100, 100}})));
end TestStabilizer;
