within BobLibTest.Chassis.Suspension.Tires.Wheels;
model TestWheelAlignment "Wheel axes, inverse mass orientation and reaction transfer"

  import Modelica.Mechanics.MultiBody.Frames;
  import Modelica.Units.Conversions;
  import BobLib.Chassis.Suspension.Tires.Wheels.WheelAlignment;

  inner Modelica.Mechanics.MultiBody.World world(g = 0, enableAnimation = false)
    annotation(Placement(transformation(origin = {-110, -70}, extent = {{-10, -10}, {10, 10}})));

  Modelica.Mechanics.MultiBody.Parts.Fixed upright(animation = false)
    annotation(Placement(transformation(origin = {-90, 0}, extent = {{-10, -10}, {10, 10}})));

  WheelAlignment dut(staticAlpha = 2, staticGamma = -3)
    annotation(Placement(transformation(origin = {-30, 0}, extent = {{-10, -10}, {10, 10}})));

  WheelAlignment restore(staticAlpha = dut.staticAlpha, staticGamma = dut.staticGamma, inverse = true)
    annotation(Placement(transformation(origin = {30, 0}, extent = {{-10, -10}, {10, 10}})));

  Modelica.Mechanics.MultiBody.Forces.WorldForceAndTorque load(
    animation = false, force = {10, 20, 30}, torque = {4, 5, 6},
    resolveInFrame = Modelica.Mechanics.MultiBody.Types.ResolveInFrameB.world)
    annotation(Placement(transformation(origin = {90, 0}, extent = {{10, -10}, {-10, 10}})));
  output Real forward[3] = dut.frame_b.R.T[1, :];
  output Real lateral[3] = dut.frame_b.R.T[2, :];
  Real expected[3, 3] = Frames.TransformationMatrices.axesRotations(
    {1, 2, 3}, {Conversions.from_deg(dut.staticGamma), 0, Conversions.from_deg(dut.staticAlpha)});

equation
  connect(upright.frame_b, dut.frame_a) annotation(Line(points = {{-80, 0}, {-40, 0}}, color = {95, 95, 95}));
  connect(dut.frame_b, restore.frame_a) annotation(Line(points = {{-20, 0}, {20, 0}}, color = {95, 95, 95}));
  connect(restore.frame_b, load.frame_b) annotation(Line(points = {{40, 0}, {80, 0}}, color = {95, 95, 95}));
  assert(max(abs(dut.frame_b.R.T - expected)) < 1e-12, "Wheel alignment error");
  assert(max(abs(restore.frame_b.R.T - identity(3))) < 1e-12, "Inverse alignment error");
  assert(max(abs(upright.frame_b.f - {10, 20, 30})) < 1e-10, "Upright force error");
  assert(max(abs(upright.frame_b.t - {4, 5, 6})) < 1e-10, "Upright torque error");
  annotation(experiment(StopTime = 0.01), Diagram(coordinateSystem(extent = {{-120, -80}, {120, 80}})));
end TestWheelAlignment;
