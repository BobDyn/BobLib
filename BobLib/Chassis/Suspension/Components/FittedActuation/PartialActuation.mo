within BobLib.Chassis.Suspension.Components.FittedActuation;

partial model PartialActuation "Tabular forces projected through fitted massless linkage geometry"

  replaceable record AxleRecord = BobLib.Records.VehicleRecord.Chassis.Suspension.DoubleWishboneBellcrankStabarRecord constrainedby BobLib.Records.VehicleRecord.Chassis.Suspension.AxleRecord;
  parameter AxleRecord pAxle "Axle geometry and force calibration";
  parameter BobLib.Records.VehicleRecord.Chassis.Suspension.AxleDW_BC_StabarRecord normalized "Common actuation geometry for fitting";
  parameter Integer kind "Actuation architecture, direct one, bellcrank two, stabilizer three";
  parameter Real lower = -0.14 "Lower bound of left-equivalent suspension coordinate in radians";
  parameter Real upper = 0.18 "Upper bound of left-equivalent suspension coordinate in radians";
  parameter Integer segments = 64 "Number of local quintic intervals";
  parameter Boolean quasiStatic = false "Disable damping for equilibrium studies" annotation(choices(checkBox = true));
  parameter Real coefficients[segments, 2, 6] = fit(
    pAxle.geometry, normalized, pAxle.stabilizer,
    lower,
    upper,
    segments, kind) "Polynomial coefficients generated from this axle calibration, or fitted at initialization";
  Modelica.Mechanics.Rotational.Interfaces.Flange_a left annotation(Placement(transformation(origin = {-100, 0}, extent = {{-10, -10}, {10, 10}})));
  Modelica.Mechanics.Rotational.Interfaces.Flange_a right annotation(Placement(transformation(origin = {100, 0}, extent = {{-10, -10}, {10, 10}})));
  Real leftValues[2];
  Real rightValues[2];
  Real leftSlope[2];
  Real rightSlope[2];
  Real leftVelocity;
  Real rightVelocity;
  Real leftForce;
  Real rightForce;

  Modelica.Blocks.Interfaces.RealOutput leftDamperForce(unit = "N");

  Modelica.Blocks.Interfaces.RealOutput rightDamperForce(unit = "N");

  Modelica.Blocks.Interfaces.RealOutput leftDamperVelocity(unit = "m/s");

  Modelica.Blocks.Interfaces.RealOutput rightDamperVelocity(unit = "m/s");
  Real twist;

equation
  for i in 1:2 loop
    leftValues[i] = evaluate(coefficients, lower, upper, left.phi, i, 0);
    rightValues[i] = evaluate(coefficients, lower, upper, -right.phi, i, 0);
    leftSlope[i] = evaluate(coefficients, lower, upper, left.phi, i, 1);
    rightSlope[i] = evaluate(coefficients, lower, upper, -right.phi, i, 1);
  end for;
  leftVelocity = leftSlope[1]*der(left.phi);
  rightVelocity = -rightSlope[1]*der(right.phi);
  leftForce = BobLib.Utilities.Math.interpolateFixed(
    pAxle.actuation.springTable[1:pAxle.actuation.springPoints, 1],
    pAxle.actuation.springTable[1:pAxle.actuation.springPoints, 2],
    pAxle.actuation.springFreeLength-leftValues[1])
    +leftDamperForce;
  rightForce = BobLib.Utilities.Math.interpolateFixed(
    pAxle.actuation.springTable[1:pAxle.actuation.springPoints, 1],
    pAxle.actuation.springTable[1:pAxle.actuation.springPoints, 2],
    pAxle.actuation.springFreeLength-rightValues[1])
    +rightDamperForce;
  leftDamperVelocity = if quasiStatic then 0 else -leftVelocity;
  leftDamperForce = if quasiStatic then 0
    else BobLib.Utilities.Math.interpolateFixed(
      pAxle.actuation.damperTable[1:pAxle.actuation.damperPoints, 1],
      pAxle.actuation.damperTable[1:pAxle.actuation.damperPoints, 2],
      leftDamperVelocity);
  rightDamperVelocity = if quasiStatic then 0 else -rightVelocity;
  rightDamperForce = if quasiStatic then 0
    else BobLib.Utilities.Math.interpolateFixed(
      pAxle.actuation.damperTable[1:pAxle.actuation.damperPoints, 1],
      pAxle.actuation.damperTable[1:pAxle.actuation.damperPoints, 2],
      rightDamperVelocity);
  twist = leftValues[2]-rightValues[2];
  left.tau = -leftForce*leftSlope[1]+pAxle.stabilizer.barRate*twist*leftSlope[2];
  right.tau = rightForce*rightSlope[1]+pAxle.stabilizer.barRate*twist*rightSlope[2];
  annotation(Icon(graphics = {Rectangle(extent = {{-80, 40}, {80, -40}}, lineColor = {0, 0, 0}), Text(extent = {{-90, 80}, {90, 50}}, textString = "%name")}), Diagram(coordinateSystem(extent = {{-100, -100}, {100, 100}})));
end PartialActuation;
