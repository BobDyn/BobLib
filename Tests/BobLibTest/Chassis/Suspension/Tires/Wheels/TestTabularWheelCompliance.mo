within BobLibTest.Chassis.Suspension.Tires.Wheels;
model TestTabularWheelCompliance "Runtime tabular wheel-stack calibration and reaction probe"

  constant BobLib.Records.VehicleRecord.Chassis.Suspension.WheelComplianceRecord defaultCompliance "Independent default table values for native runtime overrides";

  parameter Integer torqueAxis(
    min = 1,
    max = 3) = 1 "Single local axis loaded by the torque probe" annotation(Evaluate = false);

  parameter Real probeForce[3] = {100, 200, 300} "Applied world force in newtons" annotation(Evaluate = false);
  parameter Real probeTorque = 10 "Applied single-axis world torque in newton-metres" annotation(Evaluate = false);

  inner Modelica.Mechanics.MultiBody.World world(
    g = 0,
    enableAnimation = false) annotation(Placement(transformation(origin = {-110, -70}, extent = {{-10, -10}, {10, 10}})));

  Modelica.Mechanics.MultiBody.Parts.Fixed support(animation = false) annotation(Placement(transformation(origin = {-90, 0}, extent = {{-10, -10}, {10, 10}})));

  BobLib.Chassis.Suspension.Tires.Wheels.WheelCompliance dut(
    pCompliance(
      translationXPoints = defaultCompliance.translationXPoints,
      translationXTable = defaultCompliance.translationXTable,
      translationYPoints = defaultCompliance.translationYPoints,
      translationYTable = defaultCompliance.translationYTable,
      translationZPoints = defaultCompliance.translationZPoints,
      translationZTable = defaultCompliance.translationZTable,
      rotationXPoints = defaultCompliance.rotationXPoints,
      rotationXTable = defaultCompliance.rotationXTable,
      rotationYPoints = defaultCompliance.rotationYPoints,
      rotationYTable = defaultCompliance.rotationYTable,
      rotationZPoints = defaultCompliance.rotationZPoints,
      rotationZTable = defaultCompliance.rotationZTable)) annotation(Placement(transformation(origin = {0, 0}, extent = {{-20, -20}, {20, 20}})));

  Modelica.Mechanics.MultiBody.Forces.WorldForceAndTorque load(
    animation = false,
    force = probeForce,
    torque = {if i == torqueAxis then probeTorque else 0 for i in 1:3},
    resolveInFrame = Modelica.Mechanics.MultiBody.Types.ResolveInFrameB.world) annotation(Placement(transformation(origin = {90, 0}, extent = {{10, -10}, {-10, 10}})));

equation
  connect(support.frame_b, dut.frame_a) annotation(Line(points = {{-80, 0}, {-20, 0}}, color = {95, 95, 95}));
  connect(dut.frame_b, load.frame_b) annotation(Line(points = {{20, 0}, {80, 0}}, color = {95, 95, 95}));
  assert(sum((support.frame_b.f - probeForce).^2)<1e-10, "Support must carry the complete applied force");
  annotation(experiment(StopTime = 0.1), Diagram(coordinateSystem(extent = {{-120, -80}, {120, 80}})));
end TestTabularWheelCompliance;
