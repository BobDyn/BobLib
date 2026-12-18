within BobLibTest.Transmissions.Internal;
model TestSpeedGearScheduler

  BobLib.Transmissions.Internal.SpeedGearScheduler dut(nGears = 3,
    gearRatios = {3, 2, 1}, upshiftSpeeds = {10, 20}, downshiftSpeeds = {8, 18})
    annotation(Placement(transformation(extent = {{-10, -10}, {10, 10}})));

equation
  dut.vehicleSpeed = if time < 0.02 then 25 else if time < 0.04 then 19 else
    if time < 0.06 then 15 else if time < 0.08 then 7 else 9;

  when time > 0.03 then
    assert(dut.gear == 3, "Rolling start and high gear hysteresis");
  end when;

  when time > 0.05 then
    assert(dut.gear == 2, "Downshift to second");
  end when;

  when time > 0.09 then
    assert(dut.gear == 1, "Hold first below the upshift speed");
  end when;
  annotation(experiment(StopTime = 0.1));
end TestSpeedGearScheduler;
