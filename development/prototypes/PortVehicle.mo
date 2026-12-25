within;
package PortVehicle "Full EV integration of compact mechanical ports"
  model Chassis
    import Modelica.Mechanics.MultiBody.Frames;
    extends BobLib.Chassis.Interfaces.DynamicBase(final includeWheelBearings = true);
    replaceable record ChassisRecord = BobLib.Records.VehicleDefn.EVBatInvMotDiff_DWBCStabar_DWBCStabarRecord.ChassisRecord constrainedby BobLib.Records.VehicleRecord.Chassis.ChassisRecord;
    parameter ChassisRecord pChassis "Source chassis calibration";
    parameter Boolean flatRoadFastPath = true "Horizontal road specialization" annotation(choices(checkBox = true));
    parameter Real initialCornerAngles[4] = zeros(4) "Initial lower arm angles";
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
      Frames.axesRotations({1, 2, 3}, Modelica.Constants.pi/180*{tireCalibration1.wheel.geometry.staticGamma, 0, tireCalibration1.wheel.geometry.staticAlpha}, zeros(3)),
      {0, 0, -tireCalibration1.wheel.geometry.R0}) "Normal height datum";
    BobLib.Chassis.Suspension.Tires.MF52Tire tire1(pTire = tireCalibration1,
      exposeWheelBearing = true, useRoadSurface = true, includeRotorEffects = includeRotorEffects,
      flatRoadFastPath = flatRoadFastPath,
      redeclare BobLib.Chassis.Suspension.Tires.Wheels.Wheel1DOF_Y wheelModel);
    Modelica.Mechanics.MultiBody.Parts.FixedTranslation toWheel1(r = wheelReference1-uprightCG1, animation = false);
    BobLib.Utilities.Mechanics.MultiBody.ContactMechanics.RoadGround ground1(c = pChassis.frontAxle.tire.wheel.vertical.wheelC,
      d = pChassis.frontAxle.tire.wheel.vertical.wheelD, r = contactReference1, flatRoadFastPath = flatRoadFastPath);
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
      Frames.axesRotations({1, 2, 3}, Modelica.Constants.pi/180*{tireCalibration2.wheel.geometry.staticGamma, 0, tireCalibration2.wheel.geometry.staticAlpha}, zeros(3)),
      {0, 0, -tireCalibration2.wheel.geometry.R0}) "Normal height datum";
    BobLib.Chassis.Suspension.Tires.MF52Tire tire2(pTire = tireCalibration2,
      exposeWheelBearing = true, useRoadSurface = true, includeRotorEffects = includeRotorEffects,
      flatRoadFastPath = flatRoadFastPath,
      redeclare BobLib.Chassis.Suspension.Tires.Wheels.Wheel1DOF_Y wheelModel);
    Modelica.Mechanics.MultiBody.Parts.FixedTranslation toWheel2(r = wheelReference2-uprightCG2, animation = false);
    BobLib.Utilities.Mechanics.MultiBody.ContactMechanics.RoadGround ground2(c = pChassis.frontAxle.tire.wheel.vertical.wheelC,
      d = pChassis.frontAxle.tire.wheel.vertical.wheelD, r = contactReference2, flatRoadFastPath = flatRoadFastPath);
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
      Frames.axesRotations({1, 2, 3}, Modelica.Constants.pi/180*{tireCalibration3.wheel.geometry.staticGamma, 0, tireCalibration3.wheel.geometry.staticAlpha}, zeros(3)),
      {0, 0, -tireCalibration3.wheel.geometry.R0}) "Normal height datum";
    BobLib.Chassis.Suspension.Tires.MF52Tire tire3(pTire = tireCalibration3,
      exposeWheelBearing = true, useRoadSurface = true, includeRotorEffects = includeRotorEffects,
      flatRoadFastPath = flatRoadFastPath,
      redeclare BobLib.Chassis.Suspension.Tires.Wheels.Wheel1DOF_Y wheelModel);
    Modelica.Mechanics.MultiBody.Parts.FixedTranslation toWheel3(r = wheelReference3-uprightCG3, animation = false);
    BobLib.Utilities.Mechanics.MultiBody.ContactMechanics.RoadGround ground3(c = pChassis.rearAxle.tire.wheel.vertical.wheelC,
      d = pChassis.rearAxle.tire.wheel.vertical.wheelD, r = contactReference3, flatRoadFastPath = flatRoadFastPath);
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
      Frames.axesRotations({1, 2, 3}, Modelica.Constants.pi/180*{tireCalibration4.wheel.geometry.staticGamma, 0, tireCalibration4.wheel.geometry.staticAlpha}, zeros(3)),
      {0, 0, -tireCalibration4.wheel.geometry.R0}) "Normal height datum";
    BobLib.Chassis.Suspension.Tires.MF52Tire tire4(pTire = tireCalibration4,
      exposeWheelBearing = true, useRoadSurface = true, includeRotorEffects = includeRotorEffects,
      flatRoadFastPath = flatRoadFastPath,
      redeclare BobLib.Chassis.Suspension.Tires.Wheels.Wheel1DOF_Y wheelModel);
    Modelica.Mechanics.MultiBody.Parts.FixedTranslation toWheel4(r = wheelReference4-uprightCG4, animation = false);
    BobLib.Utilities.Mechanics.MultiBody.ContactMechanics.RoadGround ground4(c = pChassis.rearAxle.tire.wheel.vertical.wheelC,
      d = pChassis.rearAxle.tire.wheel.vertical.wheelD, r = contactReference4, flatRoadFastPath = flatRoadFastPath);
    BobLib.Chassis.Internal.Lite.MechanicalPorts core(redeclare record ChassisRecord = ChassisRecord, pChassis = pChassis,
      initialPosition = chassisReferencePosition, initialAngles = chassisReferenceAngles,
      initialVelocity = {initialLongitudinalVelocity, 0, 0}, initialCoordinates = cat(1, initialCornerAngles, {0}));
    replaceable model FrActuationModel = PortActuation.Stabilizer constrainedby PortActuation.PartialActuation;
    replaceable model RrActuationModel = PortActuation.Stabilizer constrainedby PortActuation.PartialActuation;
    FrActuationModel front(pAxle = pChassis.frontAxle);
    RrActuationModel rear(pAxle = pChassis.rearAxle);
    Modelica.Mechanics.Rotational.Components.SpringDamper torsion(c = pChassis.frame.torsionalStiffness, d = pChassis.frame.torsionalDamping);
    Modelica.Mechanics.Rotational.Components.Fixed torsionZero;
    Modelica.Mechanics.Translational.Components.IdealGearR2T steeringGear(useSupportR = true, ratio = 2*Modelica.Constants.pi/pChassis.frontAxle.steering.cFactor);
    Modelica.Mechanics.MultiBody.Parts.Mounting1D steeringSupport;
    BobLib.Chassis.Interfaces.ChassisBus chassisBus;
    Modelica.Blocks.Interfaces.RealOutput normalLoads[4];
    Modelica.Blocks.Interfaces.RealOutput springLengths[4];
    Modelica.Blocks.Interfaces.RealOutput rideHeights[4];
    Modelica.Blocks.Interfaces.RealOutput longitudinalVelocity = bodyVelocity[1];
    Modelica.Blocks.Interfaces.RealOutput lateralAcceleration = bodyAcceleration[2];
    parameter Real rideReferences[4, 3] = {pChassis.frontAxle.rideHeightReference,
      BobLib.Utilities.Math.Vector.mirrorXZ(pChassis.frontAxle.rideHeightReference),
      pChassis.rearAxle.rideHeightReference, BobLib.Utilities.Math.Vector.mirrorXZ(pChassis.rearAxle.rideHeightReference)} "Sprung ride references";
    Real ridePoints[4, 3];
    BobLib.Utilities.Mechanics.MultiBody.ContactMechanics.RoadSurface rideSurface[4](r = ridePoints, each flatRoadFastPath = flatRoadFastPath);
    Real rearRotation[3, 3];
    Real mid[3];
    Real heading[2, 3];
  initial equation
    tire1.wheelModel.hubAxis.w = initialLongitudinalVelocity/tireCalibration1.wheel.geometry.R0;
    tire2.wheelModel.hubAxis.w = initialLongitudinalVelocity/tireCalibration2.wheel.geometry.R0;
    tire3.wheelModel.hubAxis.w = initialLongitudinalVelocity/tireCalibration3.wheel.geometry.R0;
    tire4.wheelModel.hubAxis.w = initialLongitudinalVelocity/tireCalibration4.wheel.geometry.R0;
  equation
    connect(core.body[1], chassisFrame);
    connect(steeringWheel, steeringGear.flangeR);
    connect(steeringGear.flangeT, core.rack);
    connect(steeringGear.supportR, steeringSupport.flange_b);
    connect(steeringSupport.frame_a, core.body[1]);
    connect(front.left, core.suspension[1]);
    connect(front.right, core.suspension[2]);
    connect(rear.left, core.suspension[3]);
    connect(rear.right, core.suspension[4]);
    connect(torsion.flange_b, core.suspension[5]);
    connect(torsion.flange_a, torsionZero.flange);
    for i in 1:4 loop
      rideHeights[i] = rideSurface[i].gap;
      ridePoints[i, :] = core.position+Frames.resolve1(core.orientation,
        if i<=2 then rideReferences[i, :]-pChassis.frame.mass.rCM else mid-pChassis.frame.mass.rCM+rearRotation*(rideReferences[i, :]-mid));
    end for;
    rearRotation = [1,0,0;0,cos(core.q[5]),-sin(core.q[5]);0,sin(core.q[5]),cos(core.q[5])];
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
    connect(controlBus.chassisBus, chassisBus);
    connect(vehicleSpeed, chassisBus.vehicleSpeed);
    connect(longitudinalVelocity, chassisBus.longitudinalVelocity);
    connect(lateralAcceleration, chassisBus.bodyAcceleration_2);
    connect(core.body[4], toWheel1.frame_a);
    connect(toWheel1.frame_b, tire1.chassisFrame);
    connect(ground1.frame_b, tire1.cpFrame);
    normalLoads[1] = tire1.Fz;
    connect(wheelHub_1.flange, tire1.hubFlange);
    connect(wheelHub_1.bearingFrame, tire1.bearingFrame);
    connect(normalLoads[1], chassisBus.Fz_1);
    connect(rideHeights[1], chassisBus.rideHeight_1);
    connect(springLengths[1], chassisBus.frontLeftSpringLength);
    connect(core.body[8], toWheel2.frame_a);
    connect(toWheel2.frame_b, tire2.chassisFrame);
    connect(ground2.frame_b, tire2.cpFrame);
    normalLoads[2] = tire2.Fz;
    connect(wheelHub_2.flange, tire2.hubFlange);
    connect(wheelHub_2.bearingFrame, tire2.bearingFrame);
    connect(normalLoads[2], chassisBus.Fz_2);
    connect(rideHeights[2], chassisBus.rideHeight_2);
    connect(springLengths[2], chassisBus.frontRightSpringLength);
    connect(core.body[12], toWheel3.frame_a);
    connect(toWheel3.frame_b, tire3.chassisFrame);
    connect(ground3.frame_b, tire3.cpFrame);
    normalLoads[3] = tire3.Fz;
    connect(wheelHub_3.flange, tire3.hubFlange);
    connect(wheelHub_3.bearingFrame, tire3.bearingFrame);
    connect(normalLoads[3], chassisBus.Fz_3);
    connect(rideHeights[3], chassisBus.rideHeight_3);
    connect(springLengths[3], chassisBus.rearLeftSpringLength);
    connect(core.body[16], toWheel4.frame_a);
    connect(toWheel4.frame_b, tire4.chassisFrame);
    connect(ground4.frame_b, tire4.cpFrame);
    normalLoads[4] = tire4.Fz;
    connect(wheelHub_4.flange, tire4.hubFlange);
    connect(wheelHub_4.bearingFrame, tire4.bearingFrame);
    connect(normalLoads[4], chassisBus.Fz_4);
    connect(rideHeights[4], chassisBus.rideHeight_4);
    connect(springLengths[4], chassisBus.rearRightSpringLength);
  end Chassis;
  model FMI
    extends BobLib.Experiments.Standards.VehicleFMI(
      headless = true, initialVel = 8,
      redeclare Chassis chassis(redeclare record ChassisRecord = VehicleRecord.ChassisRecord, pChassis = pVehicle.chassis,
        chassisReferencePosition = {-0.810146083618726, 1.742472521734604e-6, 0.281770875605249},
        chassisReferenceAngles = {0, 0.00104599750922714, 0},
        initialCornerAngles = {0.0125840337509824, -0.0125840337509825, 0.00868319343639186, -0.00868319343639172}));
  end FMI;
  model Run
    FMI vehicle;
  equation
    vehicle.steeringAngleCommand = 0.03*sin(time);
    vehicle.acceleratorPedalCommand = if time<0.5 then 0.05 else 0;
    vehicle.brakePedalCommand = if time<0.5 then 0 else 0.1;
  end Run;
  model Reference
    extends BobLib.Experiments.Standards.VehicleFMI(headless = true, initialVel = 8,
      chassis(chassisReferencePosition = {-0.810146083618726, 1.742472521734604e-6, 0.281770875605249},
        chassisReferenceAngles = {0, 0.00104599750922714, 0},
        fixInitialSuspensionAngles = true,
        initialFrontLeftLowerArmAngle = 0.0125840337509824,
        initialFrontRightLowerArmAngle = -0.0125840337509825,
        initialRearLeftLowerArmAngle = 0.00868319343639186,
        initialRearRightLowerArmAngle = -0.00868319343639172,
        redeclare model FrameModel = BobLib.Chassis.Body.FrameCompX(torsionalRevolute(phi(start = 0, fixed = true)))));
  end Reference;
  model Comparison
    parameter BobLib.Drivelines.Types.DifferentialArchitecture differential = BobLib.Drivelines.Types.DifferentialArchitecture.ClutchLSD "Differential under comparison";
    parameter BobLib.Brakes.Types.Placement frontBrake = BobLib.Brakes.Types.Placement.Outboard "Front brake location";
    parameter BobLib.Brakes.Types.Placement rearBrake = BobLib.Brakes.Types.Placement.Outboard "Rear brake location";
    parameter Boolean rotors = false "Spatial rotor inertia policy" annotation(choices(checkBox = true));
    FMI candidate(differentialArchitecture = differential, frontBrakePlacement = frontBrake, rearBrakePlacement = rearBrake, includeRotorEffects = rotors);
    Reference reference(differentialArchitecture = differential, frontBrakePlacement = frontBrake, rearBrakePlacement = rearBrake, includeRotorEffects = rotors);
    Real positionError[3] = candidate.chassis.chassisFrame.r_0-reference.chassis.chassisFrame.r_0;
    Real velocityError[3] = candidate.chassis.bodyVelocity-reference.chassis.bodyVelocity;
    Real omegaError[3] = candidate.chassis.bodyAngularVelocity-reference.chassis.bodyAngularVelocity;
    Real loadError[4] = {candidate.Fz_FL-reference.Fz_FL, candidate.Fz_FR-reference.Fz_FR, candidate.Fz_RL-reference.Fz_RL, candidate.Fz_RR-reference.Fz_RR};
    Real steeringTorqueError = candidate.handwheelTorque-reference.handwheelTorque;
  equation
    candidate.steeringAngleCommand = 0.03*sin(time);
    candidate.acceleratorPedalCommand = if time<0.5 then 0.05 else 0;
    candidate.brakePedalCommand = if time<0.5 then 0 else 0.1;
    reference.steeringAngleCommand = candidate.steeringAngleCommand;
    reference.acceleratorPedalCommand = candidate.acceleratorPedalCommand;
    reference.brakePedalCommand = candidate.brakePedalCommand;
  end Comparison;
  model ReferenceRun
    Reference vehicle;
  equation
    vehicle.steeringAngleCommand = 0.03*sin(time);
    vehicle.acceleratorPedalCommand = if time<0.5 then 0.05 else 0;
    vehicle.brakePedalCommand = if time<0.5 then 0 else 0.1;
  end ReferenceRun;
end PortVehicle;
