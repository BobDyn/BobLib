within BobLibTest.Transmissions;

model TestSpeedScheduledTransmission

  BobLib.Transmissions.SpeedScheduledTransmission dut(
    pTransmission(gearRatio = 3),
    pSchedule(
      wheelRadius = 0.2,
      shiftTime = 0.01)) annotation(Placement(transformation(origin = {0, 0}, extent = {{-10, -10}, {10, 10}})));

  Modelica.Mechanics.Rotational.Sources.Speed speed(
    exact = true,
    w_ref = 30 + time*600) annotation(Placement(transformation(origin = {-60, 0}, extent = {{-10, -10}, {10, 10}})));

  Modelica.Mechanics.Rotational.Sources.ConstantTorque load(tau_constant = -10) annotation(Placement(transformation(origin = {60, 0}, extent = {{-10, -10}, {10, 10}}, rotation = 180)));

  Modelica.Blocks.Interfaces.IntegerOutput engagedGear annotation(
    Placement(transformation(origin = {100, 30}, extent = {{-10, -10}, {10, 10}})));

  inner Modelica.Mechanics.MultiBody.World world annotation(
    Placement(transformation(origin = {-90, -30}, extent = {{-10, -10}, {10, 10}})));

equation
  connect(dut.controlBus.transmissionControlBus.currentGear, engagedGear) annotation(
    Line(points = {{-10, 6}, {-20, 6}, {-20, 30}, {100, 30}}, color = {255, 127, 0}));
  connect(speed.flange, dut.drivelineFlange.flange) annotation(Line(points = {{-50, 0}, {-10, 0}}, color = {0, 0, 0}));
  connect(dut.engineFlange.flange, load.flange) annotation(Line(points = {{10, 0}, {50, 0}}, color = {0, 0, 0}));

  when time > 0.02 then
    assert(engagedGear == 1 and abs(dut.appliedRatio - 6) < 1e-6, "Hold the starting ratio");
  end when;

  when time > 0.08 then
    assert(engagedGear == 2 and dut.appliedRatio > 3 and dut.appliedRatio < 3.2, "Smooth upshift");
  end when;
  assert(abs(dut.gear.lossPower) < 1e-6, "Ideal gear power balance");
  annotation(experiment(StopTime = 0.1, Tolerance = 1e-6),
    Diagram(coordinateSystem(extent = {{-100, -40}, {100, 40}}, preserveAspectRatio = true)));
end TestSpeedScheduledTransmission;
