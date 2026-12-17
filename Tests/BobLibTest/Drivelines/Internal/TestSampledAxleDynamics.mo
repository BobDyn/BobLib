within BobLibTest.Drivelines.Internal;
model TestSampledAxleDynamics "Sample timing and reflected inertia under symmetric drive"

  BobLib.Drivelines.Internal.SampledAxleDynamics dut(
    pDriveline(inputRatio = 3, inputInertia = 0.4, halfshaft(inertia = 0.1)),
    inputSideInertia = 0.2, wheelInertia = {1, 1}, samplePeriod = 0.001,
    differentialArchitecture = BobLib.Drivelines.Types.DifferentialArchitecture.Open)
    annotation(Placement(transformation(extent = {{-20, -20}, {20, 20}})));

equation
  dut.inputTorque = 10;
  dut.roadTorque = zeros(2);
  dut.brakeCapacity = zeros(2);
  assert(abs(dut.speed[1]-dut.speed[2])<1e-10, "Symmetric axle speeds");

  when time>=0.0105 then
    assert(abs(dut.speed[1]-0.3/4.4)<1e-9, "Exactly ten completed updates with reflected inertia");
  end when;
  annotation(experiment(StopTime = 0.02));
end TestSampledAxleDynamics;
