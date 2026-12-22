within BobLib.Chassis;

model Compact "Coupled independent-coordinate chassis with fitted massless actuation"

  import Modelica.Mechanics.MultiBody.Frames;
  import Modelica.Units.SI;
  import BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.MassRecord;

  extends BobLib.Chassis.Interfaces.DynamicBase(
    final includeWheelBearings = true,
    chassisReferencePosition = BobLib.Chassis.Internal.startPosition(
      pChassis.frame.mass.rCM,
      pChassis.frame.mass.m,
      pChassis.frontAxle.masses.unsprungMass.m + pChassis.frontAxle.masses.ucaMass.m +
        pChassis.frontAxle.masses.lcaMass.m + pChassis.frontAxle.masses.tieMass.m,
      pChassis.rearAxle.masses.unsprungMass.m + pChassis.rearAxle.masses.ucaMass.m +
        pChassis.rearAxle.masses.lcaMass.m + pChassis.rearAxle.masses.tieMass.m,
      pChassis.frontAxle.tire.wheel.vertical.wheelC,
      pChassis.rearAxle.tire.wheel.vertical.wheelC));
  extends VehicleInterfaces.Icons.Chassis;
  replaceable record ChassisRecord = BobLib.Records.VehicleDefn.EVBatInvMotDiff_DWBCStabar_DWBCStabarRecord.ChassisRecord constrainedby BobLib.Records.VehicleRecord.Chassis.ChassisRecord;
  parameter ChassisRecord pChassis "Source chassis calibration";

  final parameter MassRecord pVehicleMass(m(fixed = false), rCM(each fixed = false), inertia(each fixed = false))
    "Complete vehicle mass properties including both axle sides";
  final parameter SI.Mass pTotalMass = pVehicleMass.m "Complete vehicle mass";
  final parameter SI.Position pVehicleCG[3] = pVehicleMass.rCM "Complete vehicle center of gravity";
  output SI.Velocity damperCompressionVelocity[4] "Compression-positive shaft speeds in FL, FR, RL, RR order";
  output SI.Force damperForce[4] "Signed damper resisting forces in FL, FR, RL, RR order";
  output SI.Length frontLeftSpringLength "Front-left spring length";
  output SI.Length frontRightSpringLength "Front-right spring length";
  output SI.Length rearLeftSpringLength "Rear-left spring length";
  output SI.Length rearRightSpringLength "Rear-right spring length";
  parameter Boolean flatRoadFastPath = true "Horizontal road specialization" annotation(choices(checkBox = true));
  parameter Boolean useRuntimeDamperTable = false "Runtime table files are unsupported by fitted actuation" annotation(choices(checkBox = true));
  parameter Boolean useCornerDamperTables = false "Independent runtime tables require the assembled shock model" annotation(choices(checkBox = true));
  parameter String runtimeDamperTableFile = "damper_tables.txt" "Reserved table path, rejected when runtime loading is enabled";
  parameter Boolean fixInitialSuspensionAngles = true "Compact coordinates require specified starting angles" annotation(choices(checkBox = true));
  parameter Real initialFrontLeftLowerArmAngle = 0 "Initial front-left lower arm angle in radians";
  parameter Real initialFrontRightLowerArmAngle = 0 "Initial front-right lower arm angle in radians";
  parameter Real initialRearLeftLowerArmAngle = 0 "Initial rear-left lower arm angle in radians";
  parameter Real initialRearRightLowerArmAngle = 0 "Initial rear-right lower arm angle in radians";
  final parameter Real initialCornerAngles[4] = {initialFrontLeftLowerArmAngle, initialFrontRightLowerArmAngle, initialRearLeftLowerArmAngle, initialRearRightLowerArmAngle} "Initial lower arm angles in FL, FR, RL, RR order";
  outer Modelica.Mechanics.MultiBody.World world;

  parameter BobLib.Records.VehicleRecord.Chassis.Suspension.TireRecord tireCalibration1(
    wheel(geometry(R0 = pChassis.frontAxle.tire.wheel.geometry.R0,
      rimR0 = pChassis.frontAxle.tire.wheel.geometry.rimR0, rimWidth = pChassis.frontAxle.tire.wheel.geometry.rimWidth,
      staticAlpha = 1*pChassis.frontAxle.tire.wheel.geometry.staticAlpha,
      staticGamma = 1*pChassis.frontAxle.tire.wheel.geometry.staticGamma),
      rotation = pChassis.frontAxle.tire.wheel.rotation, vertical = pChassis.frontAxle.tire.wheel.vertical,
      compliance = pChassis.frontAxle.tire.wheel.compliance), force = pChassis.frontAxle.tire.force) "Corner tire calibration";
  parameter Real wheelReference1[3] = (pChassis.frontAxle.geometry.wheelCenter) "Design wheel center";
  parameter Real uprightCG1[3] = (pChassis.frontAxle.masses.unsprungMass.rCM) "Design upright CG";
  parameter Real contactReference1[3] = wheelReference1+Frames.resolve1(
    Frames.axesRotations(
      {1, 2, 3},
      Modelica.Constants.pi/180*{tireCalibration1.wheel.geometry.staticGamma, 0, tireCalibration1.wheel.geometry.staticAlpha},
      zeros(3)),
    {0, 0, -tireCalibration1.wheel.geometry.R0}) "Normal height datum";

  BobLib.Chassis.Suspension.Tires.MF52Tire tire1(pTire = tireCalibration1,
    exposeWheelBearing = true, useRoadSurface = true, includeRotorEffects = includeRotorEffects,
    flatRoadFastPath = flatRoadFastPath,
    redeclare BobLib.Chassis.Suspension.Tires.Wheels.Wheel1DOF_Y wheelModel) annotation(Placement(transformation(origin = {-90, -60}, extent = {{-10, -10}, {10, 10}})));

  Modelica.Mechanics.MultiBody.Parts.FixedTranslation toWheel1(
    r = wheelReference1-uprightCG1,
    animation = false) annotation(Placement(transformation(origin = {-122, -60}, extent = {{-8, -8}, {8, 8}})));

  BobLib.Utilities.Mechanics.MultiBody.ContactMechanics.RoadGround ground1(
    c = pChassis.frontAxle.tire.wheel.vertical.wheelC,
    d = pChassis.frontAxle.tire.wheel.vertical.wheelD,
    r = contactReference1,
    flatRoadFastPath = flatRoadFastPath) annotation(Placement(transformation(origin = {-90, -80}, extent = {{-8, -8}, {8, 8}})));

  parameter BobLib.Records.VehicleRecord.Chassis.Suspension.TireRecord tireCalibration2(
    wheel(geometry(R0 = pChassis.frontAxle.tire.wheel.geometry.R0,
      rimR0 = pChassis.frontAxle.tire.wheel.geometry.rimR0, rimWidth = pChassis.frontAxle.tire.wheel.geometry.rimWidth,
      staticAlpha = -1*pChassis.frontAxle.tire.wheel.geometry.staticAlpha,
      staticGamma = -1*pChassis.frontAxle.tire.wheel.geometry.staticGamma),
      rotation = pChassis.frontAxle.tire.wheel.rotation, vertical = pChassis.frontAxle.tire.wheel.vertical,
      compliance = pChassis.frontAxle.tire.wheel.compliance), force = pChassis.frontAxle.tire.force) "Corner tire calibration";
  parameter Real wheelReference2[3] = BobLib.Utilities.Math.Vector.mirrorXZ(pChassis.frontAxle.geometry.wheelCenter) "Design wheel center";
  parameter Real uprightCG2[3] = BobLib.Utilities.Math.Vector.mirrorXZ(pChassis.frontAxle.masses.unsprungMass.rCM) "Design upright CG";
  parameter Real contactReference2[3] = wheelReference2+Frames.resolve1(
    Frames.axesRotations(
      {1, 2, 3},
      Modelica.Constants.pi/180*{tireCalibration2.wheel.geometry.staticGamma, 0, tireCalibration2.wheel.geometry.staticAlpha},
      zeros(3)),
    {0, 0, -tireCalibration2.wheel.geometry.R0}) "Normal height datum";

  BobLib.Chassis.Suspension.Tires.MF52Tire tire2(pTire = tireCalibration2,
    exposeWheelBearing = true, useRoadSurface = true, includeRotorEffects = includeRotorEffects,
    flatRoadFastPath = flatRoadFastPath,
    redeclare BobLib.Chassis.Suspension.Tires.Wheels.Wheel1DOF_Y wheelModel) annotation(Placement(transformation(origin = {-90, 60}, extent = {{-10, -10}, {10, 10}})));

  Modelica.Mechanics.MultiBody.Parts.FixedTranslation toWheel2(
    r = wheelReference2-uprightCG2,
    animation = false) annotation(Placement(transformation(origin = {-122, 60}, extent = {{-8, -8}, {8, 8}})));

  BobLib.Utilities.Mechanics.MultiBody.ContactMechanics.RoadGround ground2(
    c = pChassis.frontAxle.tire.wheel.vertical.wheelC,
    d = pChassis.frontAxle.tire.wheel.vertical.wheelD,
    r = contactReference2,
    flatRoadFastPath = flatRoadFastPath) annotation(Placement(transformation(origin = {-90, 36}, extent = {{-8, -8}, {8, 8}})));

  parameter BobLib.Records.VehicleRecord.Chassis.Suspension.TireRecord tireCalibration3(
    wheel(geometry(R0 = pChassis.rearAxle.tire.wheel.geometry.R0,
      rimR0 = pChassis.rearAxle.tire.wheel.geometry.rimR0, rimWidth = pChassis.rearAxle.tire.wheel.geometry.rimWidth,
      staticAlpha = 1*pChassis.rearAxle.tire.wheel.geometry.staticAlpha,
      staticGamma = 1*pChassis.rearAxle.tire.wheel.geometry.staticGamma),
      rotation = pChassis.rearAxle.tire.wheel.rotation, vertical = pChassis.rearAxle.tire.wheel.vertical,
      compliance = pChassis.rearAxle.tire.wheel.compliance), force = pChassis.rearAxle.tire.force) "Corner tire calibration";
  parameter Real wheelReference3[3] = (pChassis.rearAxle.geometry.wheelCenter) "Design wheel center";
  parameter Real uprightCG3[3] = (pChassis.rearAxle.masses.unsprungMass.rCM) "Design upright CG";
  parameter Real contactReference3[3] = wheelReference3+Frames.resolve1(
    Frames.axesRotations(
      {1, 2, 3},
      Modelica.Constants.pi/180*{tireCalibration3.wheel.geometry.staticGamma, 0, tireCalibration3.wheel.geometry.staticAlpha},
      zeros(3)),
    {0, 0, -tireCalibration3.wheel.geometry.R0}) "Normal height datum";

  BobLib.Chassis.Suspension.Tires.MF52Tire tire3(pTire = tireCalibration3,
    exposeWheelBearing = true, useRoadSurface = true, includeRotorEffects = includeRotorEffects,
    flatRoadFastPath = flatRoadFastPath,
    redeclare BobLib.Chassis.Suspension.Tires.Wheels.Wheel1DOF_Y wheelModel) annotation(Placement(transformation(origin = {90, -60}, extent = {{-10, -10}, {10, 10}})));

  Modelica.Mechanics.MultiBody.Parts.FixedTranslation toWheel3(
    r = wheelReference3-uprightCG3,
    animation = false) annotation(Placement(transformation(origin = {58, -60}, extent = {{-8, -8}, {8, 8}})));

  BobLib.Utilities.Mechanics.MultiBody.ContactMechanics.RoadGround ground3(
    c = pChassis.rearAxle.tire.wheel.vertical.wheelC,
    d = pChassis.rearAxle.tire.wheel.vertical.wheelD,
    r = contactReference3,
    flatRoadFastPath = flatRoadFastPath) annotation(Placement(transformation(origin = {90, -80}, extent = {{-8, -8}, {8, 8}})));

  parameter BobLib.Records.VehicleRecord.Chassis.Suspension.TireRecord tireCalibration4(
    wheel(geometry(R0 = pChassis.rearAxle.tire.wheel.geometry.R0,
      rimR0 = pChassis.rearAxle.tire.wheel.geometry.rimR0, rimWidth = pChassis.rearAxle.tire.wheel.geometry.rimWidth,
      staticAlpha = -1*pChassis.rearAxle.tire.wheel.geometry.staticAlpha,
      staticGamma = -1*pChassis.rearAxle.tire.wheel.geometry.staticGamma),
      rotation = pChassis.rearAxle.tire.wheel.rotation, vertical = pChassis.rearAxle.tire.wheel.vertical,
      compliance = pChassis.rearAxle.tire.wheel.compliance), force = pChassis.rearAxle.tire.force) "Corner tire calibration";
  parameter Real wheelReference4[3] = BobLib.Utilities.Math.Vector.mirrorXZ(pChassis.rearAxle.geometry.wheelCenter) "Design wheel center";
  parameter Real uprightCG4[3] = BobLib.Utilities.Math.Vector.mirrorXZ(pChassis.rearAxle.masses.unsprungMass.rCM) "Design upright CG";
  parameter Real contactReference4[3] = wheelReference4+Frames.resolve1(
    Frames.axesRotations(
      {1, 2, 3},
      Modelica.Constants.pi/180*{tireCalibration4.wheel.geometry.staticGamma, 0, tireCalibration4.wheel.geometry.staticAlpha},
      zeros(3)),
    {0, 0, -tireCalibration4.wheel.geometry.R0}) "Normal height datum";

  BobLib.Chassis.Suspension.Tires.MF52Tire tire4(pTire = tireCalibration4,
    exposeWheelBearing = true, useRoadSurface = true, includeRotorEffects = includeRotorEffects,
    flatRoadFastPath = flatRoadFastPath,
    redeclare BobLib.Chassis.Suspension.Tires.Wheels.Wheel1DOF_Y wheelModel) annotation(Placement(transformation(origin = {90, 60}, extent = {{-10, -10}, {10, 10}})));

  Modelica.Mechanics.MultiBody.Parts.FixedTranslation toWheel4(
    r = wheelReference4-uprightCG4,
    animation = false) annotation(Placement(transformation(origin = {58, 60}, extent = {{-8, -8}, {8, 8}})));

  BobLib.Utilities.Mechanics.MultiBody.ContactMechanics.RoadGround ground4(
    c = pChassis.rearAxle.tire.wheel.vertical.wheelC,
    d = pChassis.rearAxle.tire.wheel.vertical.wheelD,
    r = contactReference4,
    flatRoadFastPath = flatRoadFastPath) annotation(Placement(transformation(origin = {90, 36}, extent = {{-8, -8}, {8, 8}})));

  BobLib.Chassis.Internal.Lite.MechanicalPorts core(redeclare record ChassisRecord = ChassisRecord, pChassis = pChassis,
    initialPosition = chassisReferencePosition, initialAngles = chassisReferenceAngles,
    initialVelocity = {initialLongitudinalVelocity, 0, 0}, initialCoordinates = cat(
      1,
      initialCornerAngles,
      {0})) annotation(Placement(transformation(origin = {0, -5}, extent = {{-18, -18}, {18, 18}})));
  replaceable model FrActuationModel = BobLib.Chassis.Suspension.Components.FittedActuation.Stabilizer constrainedby BobLib.Chassis.Suspension.Components.FittedActuation.PartialActuation annotation(choicesAllMatching = true);
  replaceable model RrActuationModel = BobLib.Chassis.Suspension.Components.FittedActuation.Stabilizer constrainedby BobLib.Chassis.Suspension.Components.FittedActuation.PartialActuation annotation(choicesAllMatching = true);

  FrActuationModel front(pAxle = pChassis.frontAxle) annotation(Placement(transformation(origin = {-42, 28}, extent = {{-12, -12}, {12, 12}})));

  RrActuationModel rear(pAxle = pChassis.rearAxle) annotation(Placement(transformation(origin = {42, 28}, extent = {{-12, -12}, {12, 12}})));

  Modelica.Mechanics.Rotational.Components.SpringDamper torsion(
    c = pChassis.frame.torsionalStiffness,
    d = pChassis.frame.torsionalDamping) annotation(Placement(transformation(origin = {80, 0}, extent = {{-10, -10}, {10, 10}}, rotation = 180)));
  Modelica.Mechanics.Rotational.Components.Fixed torsionZero annotation(Placement(transformation(origin = {120, 0}, extent = {{-10, -10}, {10, 10}})));

  Modelica.Mechanics.Translational.Components.IdealGearR2T steeringGear(
    useSupportR = true,
    ratio = 2*Modelica.Constants.pi/pChassis.frontAxle.steering.cFactor) annotation(Placement(transformation(origin = {-115, 0}, extent = {{-10, -10}, {10, 10}})));
  Modelica.Mechanics.MultiBody.Parts.Mounting1D steeringSupport annotation(Placement(transformation(origin = {-75, -20}, extent = {{-10, -10}, {10, 10}})));
  BobLib.Chassis.Interfaces.ChassisBus chassisBus annotation(Placement(transformation(origin = {0, 76}, extent = {{-10, -10}, {10, 10}})));
  Modelica.Blocks.Interfaces.RealOutput normalLoads[4];
  Modelica.Blocks.Interfaces.RealOutput springLengths[4];
  Modelica.Blocks.Interfaces.RealOutput rideHeights[4];
  Modelica.Blocks.Interfaces.RealOutput longitudinalVelocity = bodyVelocity[1];
  Modelica.Blocks.Interfaces.RealOutput lateralAcceleration = bodyAcceleration[2];
  parameter Real rideReferences[4, 3] = {pChassis.frontAxle.rideHeightReference,
    BobLib.Utilities.Math.Vector.mirrorXZ(pChassis.frontAxle.rideHeightReference),
    pChassis.rearAxle.rideHeightReference, BobLib.Utilities.Math.Vector.mirrorXZ(pChassis.rearAxle.rideHeightReference)} "Sprung ride references";
  Real ridePoints[4, 3];

  BobLib.Utilities.Mechanics.MultiBody.ContactMechanics.RoadSurface rideSurface[4](
    r = ridePoints,
    each flatRoadFastPath = flatRoadFastPath) annotation(Placement(transformation(origin = {140, 25}, extent = {{-10, -10}, {10, 10}})));
  Real rearRotation[3, 3];
  Real mid[3];
  Real heading[2, 3];

initial equation
  pVehicleMass = BobLib.Utilities.Mechanics.Functions.combineSymmetricAxleMassRecords(
    pChassis.frame.mass, {pChassis.frontAxle.masses, pChassis.rearAxle.masses});
  assert(
    not useRuntimeDamperTable and not useCornerDamperTables,
    "Compact fitted actuation requires record damper tables");
  assert(fixInitialSuspensionAngles, "Compact coordinates require specified initial suspension angles");
  tire1.wheelModel.hubAxis.w = initialLongitudinalVelocity/tireCalibration1.wheel.geometry.R0;
  tire2.wheelModel.hubAxis.w = initialLongitudinalVelocity/tireCalibration2.wheel.geometry.R0;
  tire3.wheelModel.hubAxis.w = initialLongitudinalVelocity/tireCalibration3.wheel.geometry.R0;
  tire4.wheelModel.hubAxis.w = initialLongitudinalVelocity/tireCalibration4.wheel.geometry.R0;

equation
  damperCompressionVelocity = {front.leftDamperVelocity, front.rightDamperVelocity, rear.leftDamperVelocity, rear.rightDamperVelocity};
  damperForce = {front.leftDamperForce, front.rightDamperForce, rear.leftDamperForce, rear.rightDamperForce};
  {frontLeftSpringLength, frontRightSpringLength, rearLeftSpringLength, rearRightSpringLength} = springLengths;
  connect(core.body[1], chassisFrame) annotation(Line(points = {{18, -5}, {30, -5}, {30, -92}, {0, -92}, {0, -100}}, color = {95, 95, 95}));
  connect(steeringWheel, steeringGear.flangeR) annotation(Line(points = {{-160, 0}, {-125, 0}}, color = {95, 95, 95}));
  connect(steeringGear.flangeT, core.rack) annotation(Line(points = {{-105, 0}, {-18, 0}, {-18, -5}}, color = {95, 95, 95}));
  connect(steeringGear.supportR, steeringSupport.flange_b) annotation(Line(points = {{-115, -10}, {-115, -20}, {-65, -20}}, color = {95, 95, 95}));
  connect(steeringSupport.frame_a, core.body[1]) annotation(Line(points = {{-75, -30}, {24, -30}, {24, -5}, {18, -5}}, color = {95, 95, 95}));
  connect(front.left, core.suspension[1]) annotation(Line(points = {{-54, 28}, {-60, 28}, {-60, -36}, {0, -36}, {0, -23}}, color = {95, 95, 95}));
  connect(front.right, core.suspension[2]) annotation(Line(points = {{-30, 28}, {-24, 28}, {-24, -30}, {0, -30}, {0, -23}}, color = {95, 95, 95}));
  connect(rear.left, core.suspension[3]) annotation(Line(points = {{30, 28}, {24, 28}, {24, -36}, {0, -36}, {0, -23}}, color = {95, 95, 95}));
  connect(rear.right, core.suspension[4]) annotation(Line(points = {{54, 28}, {60, 28}, {60, -42}, {0, -42}, {0, -23}}, color = {95, 95, 95}));
  connect(torsion.flange_b, core.suspension[5]) annotation(Line(points = {{70, 0}, {60, 0}, {60, -48}, {0, -48}, {0, -23}}, color = {95, 95, 95}));
  connect(torsion.flange_a, torsionZero.flange) annotation(Line(points = {{90, 0}, {120, 0}}, color = {95, 95, 95}));
  for i in 1:4 loop
    rideHeights[i] = rideSurface[i].gap;
    ridePoints[i, :] = core.position+Frames.resolve1(core.orientation,
      if i<=2 then rideReferences[i, :]-pChassis.frame.mass.rCM else mid-pChassis.frame.mass.rCM+rearRotation*(rideReferences[i, :]-mid));
  end for;
  rearRotation = [1, 0, 0;0, cos(core.q[5]), -sin(core.q[5]);0, sin(core.q[5]), cos(core.q[5])];
  mid = (pChassis.frame.frontReference+pChassis.frame.rearReference)/2;
  springLengths = {front.leftValues[1], front.rightValues[1], rear.leftValues[1], rear.rightValues[1]};
  {Fz_1, Fz_2, Fz_3, Fz_4} = normalLoads;
  heading[1, :] = Frames.resolve2(core.orientation, Frames.resolve1(tire1.cpFrame.R, {1, 0, 0}));
  heading[2, :] = Frames.resolve2(core.orientation, Frames.resolve1(tire2.cpFrame.R, {1, 0, 0}));
  leftSteerAngle = atan2(heading[1, 2], heading[1, 1]);
  rightSteerAngle = atan2(heading[2, 2], heading[2, 1]);
  avgSteerAngle = (leftSteerAngle+rightSteerAngle)/2;
  bodyVelocity = core.velocity;
  bodyAngularVelocity = core.omega;
  bodyAcceleration = core.acceleration[1:3];
  vehicleSpeed = sqrt(bodyVelocity*bodyVelocity);
  connect(controlBus.chassisBus, chassisBus) annotation(Line(visible = false, points = {{0, 76}, {0, 76}}));
  connect(vehicleSpeed, chassisBus.vehicleSpeed) annotation(Line(visible = false, points = {{0, 76}, {0, 76}}));
  connect(
    longitudinalVelocity,
    chassisBus.longitudinalVelocity) annotation(Line(visible = false, points = {{0, 76}, {0, 76}}));
  connect(
    lateralAcceleration,
    chassisBus.bodyAcceleration_2) annotation(Line(visible = false, points = {{0, 76}, {0, 76}}));
  connect(core.body[4], toWheel1.frame_a) annotation(Line(points = {{18, -5}, {24, -5}, {24, -52}, {-130, -52}, {-130, -60}}, color = {95, 95, 95}));
  connect(toWheel1.frame_b, tire1.chassisFrame) annotation(Line(points = {{-114, -60}, {-100, -60}}, color = {95, 95, 95}));
  connect(ground1.frame_b, tire1.cpFrame) annotation(Line(points = {{-90, -72}, {-90, -70}}, color = {95, 95, 95}));
  normalLoads[1] = tire1.Fz;
  connect(wheelHub_1.flange, tire1.hubFlange) annotation(Line(points = {{-90, -100}, {-80, -100}, {-80, -60}}, color = {95, 95, 95}));
  connect(wheelHub_1.bearingFrame, tire1.bearingFrame) annotation(Line(points = {{-90, -100}, {-90, -50}}, color = {95, 95, 95}));
  connect(normalLoads[1], chassisBus.Fz_1) annotation(Line(visible = false, points = {{0, 76}, {0, 76}}));
  connect(rideHeights[1], chassisBus.rideHeight_1) annotation(Line(visible = false, points = {{0, 76}, {0, 76}}));
  connect(
    springLengths[1],
    chassisBus.frontLeftSpringLength) annotation(Line(visible = false, points = {{0, 76}, {0, 76}}));
  connect(core.body[8], toWheel2.frame_a) annotation(Line(points = {{18, -5}, {24, -5}, {24, 48}, {-130, 48}, {-130, 60}}, color = {95, 95, 95}));
  connect(toWheel2.frame_b, tire2.chassisFrame) annotation(Line(points = {{-114, 60}, {-100, 60}}, color = {95, 95, 95}));
  connect(ground2.frame_b, tire2.cpFrame) annotation(Line(points = {{-90, 44}, {-90, 50}}, color = {95, 95, 95}));
  normalLoads[2] = tire2.Fz;
  connect(wheelHub_2.flange, tire2.hubFlange) annotation(Line(points = {{-90, 100}, {-80, 100}, {-80, 60}}, color = {95, 95, 95}));
  connect(wheelHub_2.bearingFrame, tire2.bearingFrame) annotation(Line(points = {{-90, 100}, {-90, 70}}, color = {95, 95, 95}));
  connect(normalLoads[2], chassisBus.Fz_2) annotation(Line(visible = false, points = {{0, 76}, {0, 76}}));
  connect(rideHeights[2], chassisBus.rideHeight_2) annotation(Line(visible = false, points = {{0, 76}, {0, 76}}));
  connect(
    springLengths[2],
    chassisBus.frontRightSpringLength) annotation(Line(visible = false, points = {{0, 76}, {0, 76}}));
  connect(core.body[12], toWheel3.frame_a) annotation(Line(points = {{18, -5}, {24, -5}, {24, -52}, {50, -52}, {50, -60}}, color = {95, 95, 95}));
  connect(toWheel3.frame_b, tire3.chassisFrame) annotation(Line(points = {{66, -60}, {80, -60}}, color = {95, 95, 95}));
  connect(ground3.frame_b, tire3.cpFrame) annotation(Line(points = {{90, -72}, {90, -70}}, color = {95, 95, 95}));
  normalLoads[3] = tire3.Fz;
  connect(wheelHub_3.flange, tire3.hubFlange) annotation(Line(points = {{90, -100}, {100, -100}, {100, -60}}, color = {95, 95, 95}));
  connect(wheelHub_3.bearingFrame, tire3.bearingFrame) annotation(Line(points = {{90, -100}, {90, -50}}, color = {95, 95, 95}));
  connect(normalLoads[3], chassisBus.Fz_3) annotation(Line(visible = false, points = {{0, 76}, {0, 76}}));
  connect(rideHeights[3], chassisBus.rideHeight_3) annotation(Line(visible = false, points = {{0, 76}, {0, 76}}));
  connect(
    springLengths[3],
    chassisBus.rearLeftSpringLength) annotation(Line(visible = false, points = {{0, 76}, {0, 76}}));
  connect(core.body[16], toWheel4.frame_a) annotation(Line(points = {{18, -5}, {24, -5}, {24, 48}, {50, 48}, {50, 60}}, color = {95, 95, 95}));
  connect(toWheel4.frame_b, tire4.chassisFrame) annotation(Line(points = {{66, 60}, {80, 60}}, color = {95, 95, 95}));
  connect(ground4.frame_b, tire4.cpFrame) annotation(Line(points = {{90, 44}, {90, 50}}, color = {95, 95, 95}));
  normalLoads[4] = tire4.Fz;
  connect(wheelHub_4.flange, tire4.hubFlange) annotation(Line(points = {{90, 100}, {100, 100}, {100, 60}}, color = {95, 95, 95}));
  connect(wheelHub_4.bearingFrame, tire4.bearingFrame) annotation(Line(points = {{90, 100}, {90, 70}}, color = {95, 95, 95}));
  connect(normalLoads[4], chassisBus.Fz_4) annotation(Line(visible = false, points = {{0, 76}, {0, 76}}));
  connect(rideHeights[4], chassisBus.rideHeight_4) annotation(Line(visible = false, points = {{0, 76}, {0, 76}}));
  connect(
    springLengths[4],
    chassisBus.rearRightSpringLength) annotation(Line(visible = false, points = {{0, 76}, {0, 76}}));
  annotation(Documentation(info = "<html><p>Experimental alternative to DoubleWishbone and IndependentCoordinates using the same DynamicBase vehicle contract. The coupled core owns body inertia and geometric constraints. Replaceable fitted actuation, tires and road contacts supply forces through mechanical ports. This retains the existing compact equations and bounded suspension fits. Per-calibration equilibrium and broader road validation remain required.</p></html>"));
end Compact;
