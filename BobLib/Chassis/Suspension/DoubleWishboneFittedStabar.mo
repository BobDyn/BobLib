within BobLib.Chassis.Suspension;

model DoubleWishboneFittedStabar "Fitted actuation with independent-coordinate bodies and tire dynamics"

  extends BobLib.Chassis.Suspension.BaseClasses.PartialDoubleWishboneAxle(
    redeclare record AxleRecord = BobLib.Records.VehicleRecord.Chassis.Suspension.DoubleWishboneBellcrankStabarRecord,
    useIndependentCoordinates = true);

  BobLib.Chassis.Suspension.Components.FittedActuation.Stabilizer actuation(
    pAxle = pAxle,
    quasiStatic = quasiStatic) annotation(Placement(transformation(origin = {0, -60}, extent = {{-30, -20}, {30, 20}})));

initial equation
  assert(
    not useRuntimeDamperTable,
    "Fitted actuation requires record damper tables, runtime table files are unsupported");

equation
  connect(actuation.left, leftMappedCorner.axis) annotation(Line(points = {{-30, -60}, {-100, -60}, {-100, 34}, {-89, 34}}, color = {0, 0, 0}));
  connect(actuation.right, rightMappedCorner.axis) annotation(Line(points = {{30, -60}, {40, -60}, {40, 34}, {49, 34}}, color = {0, 0, 0}));
  connect(
    actuation.leftDamperVelocity,
    axleBus.leftDamperCompressionVelocity) annotation(Line(visible = false, points = {{180, 140}, {180, 140}}));
  connect(
    actuation.leftDamperForce,
    axleBus.leftDamperForce) annotation(Line(visible = false, points = {{180, 140}, {180, 140}}));
  connect(
    actuation.rightDamperVelocity,
    axleBus.rightDamperCompressionVelocity) annotation(Line(visible = false, points = {{180, 140}, {180, 140}}));
  connect(
    actuation.rightDamperForce,
    axleBus.rightDamperForce) annotation(Line(visible = false, points = {{180, 140}, {180, 140}}));
  leftSpringLength = actuation.leftValues[1];
  rightSpringLength = actuation.rightValues[1];
  stabarAngle = -actuation.twist;
end DoubleWishboneFittedStabar;
