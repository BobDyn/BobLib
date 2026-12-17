within BobLibTest.Transmissions.Internal;
model TestVariableRatioGear

  BobLib.Transmissions.Internal.VariableRatioGear dut(useSupport = true, efficiency = 0.9, ratio = 3 - time)
    annotation(Placement(transformation(extent = {{-10, -10}, {10, 10}})));

  Modelica.Mechanics.Rotational.Sources.Speed speed(exact = true, w_ref = 30)
    annotation(Placement(transformation(extent = {{-70, -10}, {-50, 10}})));

  Modelica.Mechanics.Rotational.Sources.Torque load(tau = if time < 0.05 then -10 else 10)
    annotation(Placement(transformation(extent = {{70, -10}, {50, 10}})));
  Modelica.Mechanics.Rotational.Components.Fixed mount
    annotation(Placement(transformation(extent = {{-10, -60}, {10, -40}})));

equation
  connect(dut.support, mount.flange) annotation(Line(points = {{0, -10}, {0, -50}}, color = {0, 0, 0}));
  connect(speed.flange, dut.inputFlange) annotation(Line(points = {{-50, 0}, {-10, 0}}, color = {0, 0, 0}));
  connect(dut.outputFlange, load.flange) annotation(Line(points = {{10, 0}, {50, 0}}, color = {0, 0, 0}));
  assert(abs(dut.inputFlange.tau + dut.outputFlange.tau + dut.support.tau) < 1e-7, "Housing reaction");
  assert(dut.lossPower > 0, "Dissipation in both directions");
  annotation(experiment(StopTime = 0.1));
end TestVariableRatioGear;
