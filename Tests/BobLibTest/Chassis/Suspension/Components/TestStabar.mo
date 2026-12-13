within BobLibTest.Chassis.Suspension.Components;

model TestStabar

  import BobLib.Records.VehicleDefn.EVBatInvMotDiff_DWBCStabar_DWBCStabarRecord;

  parameter EVBatInvMotDiff_DWBCStabar_DWBCStabarRecord pVehicle "Complete vehicle calibration record; subsystem records are passed to the selected models" annotation(Dialog(group = "Calibration"));

  parameter Modelica.Units.SI.Velocity heaveRate = 0.01 "Upward speed of both drop-link pickups" annotation(Dialog(group = "Operating settings"));
  final parameter Modelica.Units.SI.Length droplinkLength = Modelica.Math.Vectors.norm(
    pVehicle.chassis.frontAxle.actuation.bellcrankStabarPickup - pVehicle.chassis.frontAxle.stabilizer.leftArmEnd) "Drop-link length in the reference geometry";
  inner parameter Real linkDiameter = 0.020 "Diameter of links in the MultiBody animation; does not set structural stiffness" annotation(Dialog(group = "Animation"));
  inner parameter Real jointDiameter = 0.030 "Diameter of joints in the MultiBody animation; does not set joint geometry" annotation(Dialog(group = "Animation"));
  inner parameter Boolean headless = false "Disable MultiBody animation geometry for simulation without visualization" annotation(Dialog(group = "Animation"), choices(checkBox = true));

  inner Modelica.Mechanics.MultiBody.World world(n = {0, 0, -1}) annotation(
    Placement(transformation(origin = {-170, -70}, extent = {{-10, -10}, {10, 10}})));

  Modelica.Mechanics.MultiBody.Parts.Fixed mountFixture(
    r = {pVehicle.chassis.frontAxle.stabilizer.leftBarEnd[1], 0, pVehicle.chassis.frontAxle.stabilizer.leftBarEnd[3]},
    animation = false) annotation(
    Placement(transformation(origin = {0, -40}, extent = {{-10, -10}, {10, 10}}, rotation = 90)));

  BobLib.Chassis.Suspension.Components.Stabar stabar(
    pStabar = pVehicle.chassis.frontAxle.stabilizer,
    leftDroplinkEnd = pVehicle.chassis.frontAxle.actuation.bellcrankStabarPickup,
    linkDiameter = linkDiameter,
    jointDiameter = jointDiameter) annotation(
    Placement(transformation(origin = {0, -4}, extent = {{-20, -20}, {20, 20}})));

  // Heave input: both drop links rise together at constant speed
  Modelica.Mechanics.MultiBody.Parts.Fixed heaveFixed(r = {0, 0, 0}, animation = false) annotation(
    Placement(transformation(origin = {-140, 30}, extent = {{-10, -10}, {10, 10}})));

  Modelica.Mechanics.MultiBody.Joints.Prismatic heave(
    n = {0, 0, 1},
    useAxisFlange = true,
    animation = false,
    s(start = 0, fixed = true)) annotation(
    Placement(transformation(origin = {-110, 30}, extent = {{-10, -10}, {10, 10}})));

  Modelica.Mechanics.Translational.Sources.ConstantSpeed heaveSpeed(v_fixed = heaveRate) annotation(
    Placement(transformation(origin = {-110, 60}, extent = {{-10, -10}, {10, 10}})));

  Modelica.Mechanics.MultiBody.Parts.FixedTranslation toLeftDroplink(
    r = pVehicle.chassis.frontAxle.actuation.bellcrankStabarPickup,
    animation = false) annotation(
    Placement(transformation(origin = {-70, 30}, extent = {{-10, -10}, {10, 10}})));

  Modelica.Mechanics.MultiBody.Parts.FixedTranslation toRightDroplink(
    r = BobLib.Utilities.Math.Vector.mirrorXZ(pVehicle.chassis.frontAxle.actuation.bellcrankStabarPickup),
    animation = false) annotation(
    Placement(transformation(origin = {50, 30}, extent = {{-10, -10}, {10, 10}})));

equation
  connect(mountFixture.frame_b, stabar.supportFrame) annotation(
    Line(points = {{0, -30}, {0, -10}}, color = {95, 95, 95}));
  connect(heaveFixed.frame_b, heave.frame_a) annotation(
    Line(points = {{-130, 30}, {-120, 30}}, color = {95, 95, 95}));
  connect(heaveSpeed.flange, heave.axis) annotation(
    Line(points = {{-100, 60}, {-96, 60}, {-96, 44}, {-102, 44}, {-102, 36}}, color = {0, 127, 0}));
  connect(heave.frame_b, toLeftDroplink.frame_a) annotation(
    Line(points = {{-100, 30}, {-80, 30}}, color = {95, 95, 95}));
  connect(heave.frame_b, toRightDroplink.frame_a) annotation(
    Line(points = {{-100, 30}, {-90, 30}, {-90, 44}, {36, 44}, {36, 30}, {40, 30}}, color = {95, 95, 95}));
  connect(toLeftDroplink.frame_b, stabar.leftDroplinkFrame) annotation(
    Line(points = {{-60, 30}, {-40, 30}, {-40, 0}, {-20, 0}}, color = {95, 95, 95}));
  connect(toRightDroplink.frame_b, stabar.rightDroplinkFrame) annotation(
    Line(points = {{60, 30}, {64, 30}, {64, 0}, {20, 0}}, color = {95, 95, 95}));

  // Pure heave rotates the bar in its mounts without twisting it.
  assert(abs(stabar.spring.phi_rel) < 1e-9, "Equal drop-link travel must not twist the bar");
  assert(abs(stabar.toLeftArmEnd.frame_b.r_0[1] - stabar.toRightArmEnd.frame_b.r_0[1]) < 1e-7 and
    abs(stabar.toLeftArmEnd.frame_b.r_0[3] - stabar.toRightArmEnd.frame_b.r_0[3]) < 1e-7,
    "Both arms must follow the same rotation without bar twist");
  assert(abs(stabar.toLeftArmEnd.frame_b.r_0[2] - stabar.toRightArmEnd.frame_b.r_0[2] -
    2*pVehicle.chassis.frontAxle.stabilizer.leftArmEnd[2]) < 1e-7,
    "Stabilizer rotation must preserve the lateral pickup spacing");
  assert(abs(Modelica.Math.Vectors.norm(stabar.toLeftArmEnd.frame_b.r_0 - stabar.leftDroplinkFrame.r_0) - droplinkLength) < 1e-9 and
    abs(Modelica.Math.Vectors.norm(stabar.toRightArmEnd.frame_b.r_0 - stabar.rightDroplinkFrame.r_0) - droplinkLength) < 1e-9,
    "Both drop links must keep their length");
  annotation(
    experiment(StartTime = 0, StopTime = 3, Tolerance = 1e-06, Interval = 0.002),
    Diagram(coordinateSystem(extent = {{-180, -80}, {80, 80}}, preserveAspectRatio = true)),
    Icon(coordinateSystem(extent = {{-140, -60}, {140, 60}})));
end TestStabar;
