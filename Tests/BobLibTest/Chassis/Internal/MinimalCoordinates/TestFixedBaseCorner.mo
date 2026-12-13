within BobLibTest.Chassis.Internal.MinimalCoordinates;

model TestFixedBaseCorner "Compare analytical corner dynamics with the existing constrained MBD corner"

  model ReferenceRod "Expose the reference rod energy for comparison"

    extends BobLib.Chassis.Suspension.Components.Rod;
    Modelica.Units.SI.Energy kineticEnergy;
    Modelica.Units.SI.Velocity centerVelocity[3];

  equation
    centerVelocity = body.v_0+Modelica.Mechanics.MultiBody.Frames.resolve1(body.frame_a.R, cross(body.w_a, body.r_CM));
    kineticEnergy = 0.5*body.m*(centerVelocity*centerVelocity)+0.5*body.w_a*(body.I*body.w_a);
  end ReferenceRod;

  model ReferenceLoop "Expose the lower-arm drive of the existing mechanism"

    extends BobLib.Chassis.Suspension.Components.WishboneUprightLoop;
    Modelica.Mechanics.Rotational.Interfaces.Flange_a drive annotation(Placement(transformation(origin = {-100, 0}, extent = {{-10, -10}, {10, 10}})));

  equation
    connect(drive, lowerJoint_i.axis) annotation(Line(points = {{-100, 0}, {-80, 0}, {-80, -50}, {-65, -50}}, color = {95, 95, 95}));
  end ReferenceLoop;

  import Modelica.Units.SI;
  import Modelica.Mechanics.MultiBody.Frames;
  parameter BobLib.Records.VehicleDefn.EVBatInvMotDiff_DWBCStabar_DWBCStabarRecord pVehicle "Reference vehicle calibration";
  parameter Boolean rear = false "Use rear axle geometry and mass calibration" annotation(choices(checkBox = true));
  parameter Boolean prescribed = true "Prescribe motion, otherwise integrate both corners independently" annotation(choices(checkBox = true));
  parameter Boolean loaded = true "Apply three-dimensional wheel forces and moments" annotation(choices(checkBox = true));
  parameter Real motionScale = 1 "Scale prescribed travel excitation";
  parameter Real side = 1 "One for left corner, minus one for reflected right corner";
  parameter Real reflection[3, 3] = diagonal({1, side, 1}) "Mirror polar vectors across the vehicle XZ plane";
  parameter BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.DoubleWishbone.WishboneUprightLoopRecord sourceGeometry = if rear then pVehicle.chassis.rearAxle.geometry
    else pVehicle.chassis.frontAxle.geometry "Selected reference geometry";
  parameter BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.AxleMassRecord sourceMasses = if rear then pVehicle.chassis.rearAxle.masses
    else pVehicle.chassis.frontAxle.masses "Selected reference inertias";
  parameter BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.DoubleWishbone.WishboneUprightLoopRecord pGeometry(
    upperFore_i = reflection*sourceGeometry.upperFore_i, upperAft_i = reflection*sourceGeometry.upperAft_i,
    lowerFore_i = reflection*sourceGeometry.lowerFore_i, lowerAft_i = reflection*sourceGeometry.lowerAft_i,
    upper_o = reflection*sourceGeometry.upper_o, lower_o = reflection*sourceGeometry.lower_o,
    tie_o = reflection*sourceGeometry.tie_o, wheelCenter = reflection*sourceGeometry.wheelCenter) "Corner calibration including reflection";
  parameter BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.AxleMassRecord pMasses(
    lcaMass(
      m = sourceMasses.lcaMass.m,
      rCM = reflection*sourceMasses.lcaMass.rCM,
      inertia = reflection*sourceMasses.lcaMass.inertia*reflection),
    ucaMass(
      m = sourceMasses.ucaMass.m,
      rCM = reflection*sourceMasses.ucaMass.rCM,
      inertia = reflection*sourceMasses.ucaMass.inertia*reflection),
    unsprungMass(
      m = sourceMasses.unsprungMass.m,
      rCM = reflection*sourceMasses.unsprungMass.rCM,
      inertia = reflection*sourceMasses.unsprungMass.inertia*reflection),
    tieMass(
      m = sourceMasses.tieMass.m,
      rCM = reflection*sourceMasses.tieMass.rCM,
      inertia = reflection*sourceMasses.tieMass.inertia*reflection)) "Reflected mass calibration";
  parameter SI.Position rack[3] = reflection*(if rear then pVehicle.chassis.rearAxle.steering.leftPickup else pVehicle.chassis.frontAxle.steering.leftPickup) "Fixed rack pickup";
  inner parameter Boolean headless = true "Disable animation" annotation(choices(checkBox = true));
  inner Modelica.Mechanics.MultiBody.World world(
    n = {0, 0, -1},
    g = 9.80665,
    enableAnimation = false) annotation(Placement(transformation(origin = {-230, -170}, extent = {{-10, -10}, {10, 10}})));
  BobLib.Chassis.Internal.MinimalCoordinates.FixedBaseCorner candidate(pGeometry = pGeometry, pMasses = pMasses, rack = rack,
    q(
      start = 0,
      fixed = not prescribed), w(
        start = 0,
        fixed = not prescribed)) annotation(Placement(transformation(origin = {-150, 0}, extent = {{-10, -10}, {10, 10}})));
  ReferenceLoop reference(pDW = pGeometry, linkDiameter = 0.02, jointDiameter = 0.03,
    lowerJoint_i(
      useAxisFlange = true,
      stateSelect = if prescribed then StateSelect.never else StateSelect.always,
      phi(start = 0, fixed = not prescribed),
      w(
        start = 0,
        fixed = not prescribed))) annotation(Placement(transformation(origin = {40, 0}, extent = {{-20, -20}, {20, 20}})));
  Modelica.Mechanics.MultiBody.Parts.Fixed lower(
    r = (pGeometry.lowerFore_i+pGeometry.lowerAft_i)/2,
    animation = false) annotation(Placement(transformation(origin = {-10, -30}, extent = {{-10, -10}, {10, 10}})));
  Modelica.Mechanics.MultiBody.Parts.Fixed upper(
    r = (pGeometry.upperFore_i+pGeometry.upperAft_i)/2,
    animation = false) annotation(Placement(transformation(origin = {-10, 30}, extent = {{-10, -10}, {10, 10}})));
  Modelica.Mechanics.MultiBody.Parts.Fixed rackMount(
    r = rack,
    animation = false) annotation(Placement(transformation(origin = {200, 40}, extent = {{-10, -10}, {10, 10}})));
  ReferenceRod tie(
    r_a = rack,
    r_b = pGeometry.tie_o,
    pRod = pMasses.tieMass,
    useMass = true,
    linkDiameter = 0.02,
    jointDiameter = 0.03) annotation(Placement(transformation(origin = {140, 40}, extent = {{-10, -10}, {10, 10}})));
  Modelica.Mechanics.MultiBody.Parts.FixedTranslation tiePickup(
    r = pGeometry.tie_o-pGeometry.lower_o,
    animation = false) annotation(Placement(transformation(origin = {90, 20}, extent = {{-10, -10}, {10, 10}})));
  Modelica.Mechanics.MultiBody.Parts.FixedTranslation wheelCenter(
    r = pGeometry.wheelCenter-pGeometry.lower_o,
    animation = false) annotation(Placement(transformation(origin = {90, -60}, extent = {{-10, -10}, {10, 10}})));
  Modelica.Mechanics.MultiBody.Forces.WorldForceAndTorque load(
    resolveInFrame = Modelica.Mechanics.MultiBody.Types.ResolveInFrameB.world,
    animation = false) annotation(Placement(transformation(origin = {140, -100}, extent = {{-10, -10}, {10, 10}})));
  Modelica.Mechanics.Rotational.Sources.Position candidateMotion(exact = true) if prescribed annotation(Placement(visible = prescribed, transformation(origin = {-210, 70}, extent = {{-10, -10}, {10, 10}})));
  Modelica.Mechanics.Rotational.Sources.Position referenceMotion(exact = true) if prescribed annotation(Placement(visible = prescribed, transformation(origin = {-10, 90}, extent = {{-10, -10}, {10, 10}})));
  Modelica.Mechanics.Rotational.Sources.Torque candidateDrive if not prescribed annotation(Placement(visible = not prescribed, transformation(origin = {-210, 110}, extent = {{-10, -10}, {10, 10}})));
  Modelica.Mechanics.Rotational.Sources.Torque referenceDrive if not prescribed annotation(Placement(visible = not prescribed, transformation(origin = {-10, 130}, extent = {{-10, -10}, {10, 10}})));
  Modelica.Mechanics.MultiBody.Parts.Body lowerBody(m = pMasses.lcaMass.m, r_CM = pMasses.lcaMass.rCM-pGeometry.lower_o,
    I_11 = pMasses.lcaMass.inertia[1, 1], I_22 = pMasses.lcaMass.inertia[2, 2], I_33 = pMasses.lcaMass.inertia[3, 3],
    I_21 = pMasses.lcaMass.inertia[2, 1], I_31 = pMasses.lcaMass.inertia[3, 1], I_32 = pMasses.lcaMass.inertia[3, 2], animation = false, useQuaternions = false) annotation(Placement(transformation(origin = {40, -70}, extent = {{-10, -10}, {10, 10}})));
  Modelica.Mechanics.MultiBody.Parts.Body upperBody(m = pMasses.ucaMass.m, r_CM = pMasses.ucaMass.rCM-pGeometry.upper_o,
    I_11 = pMasses.ucaMass.inertia[1, 1], I_22 = pMasses.ucaMass.inertia[2, 2], I_33 = pMasses.ucaMass.inertia[3, 3],
    I_21 = pMasses.ucaMass.inertia[2, 1], I_31 = pMasses.ucaMass.inertia[3, 1], I_32 = pMasses.ucaMass.inertia[3, 2], animation = false, useQuaternions = false) annotation(Placement(transformation(origin = {40, 70}, extent = {{-10, -10}, {10, 10}})));
  Modelica.Mechanics.MultiBody.Parts.Body upright(m = pMasses.unsprungMass.m, r_CM = pMasses.unsprungMass.rCM-pGeometry.lower_o,
    I_11 = pMasses.unsprungMass.inertia[1, 1], I_22 = pMasses.unsprungMass.inertia[2, 2], I_33 = pMasses.unsprungMass.inertia[3, 3],
    I_21 = pMasses.unsprungMass.inertia[2, 1], I_31 = pMasses.unsprungMass.inertia[3, 1], I_32 = pMasses.unsprungMass.inertia[3, 2], animation = false, useQuaternions = false) annotation(Placement(transformation(origin = {140, -40}, extent = {{-10, -10}, {10, 10}})));
  SI.Angle command = motionScale*side*(0.08*sin(6*time)+0.02*sin(17*time));
  SI.Force force[3] = if loaded then {20*sin(3*time), -15*cos(5*time), 30*sin(4*time)} else zeros(3);
  SI.Torque moment[3] = if loaded then {2*cos(2*time), 3*sin(7*time), -cos(4*time)} else zeros(3);
  SI.Force referenceForce[3];
  SI.Torque referenceMoment[3];
  SI.Energy referenceEnergy;
  SI.Velocity centerVelocity[3, 3];
  SI.Torque torqueError;
  SI.Position wheelError[3];
  SI.Force forceError[3];
  SI.Torque momentError[3];
  Real rotationError[3, 3];
  SI.Energy energyError;
  SI.Angle coordinateError;
  SI.AngularVelocity speedError;
  SI.Energy suppliedWork(start = 0, fixed = true);
  SI.Energy initialEnergy;
  SI.Energy energyBalance;

initial equation
  initialEnergy = candidate.kineticEnergy + candidate.potentialEnergy;

equation
  der(initialEnergy) = 0;
  connect(lower.frame_b, reference.lowerFrame_i) annotation(Line(points = {{0, -30}, {10, -30}, {10, -12}, {20, -12}}, color = {95, 95, 95}));
  connect(upper.frame_b, reference.upperFrame_i) annotation(Line(points = {{0, 30}, {10, 30}, {10, 12}, {20, 12}}, color = {95, 95, 95}));
  connect(rackMount.frame_b, tie.frame_a) annotation(Line(points = {{210, 40}, {220, 40}, {220, 90}, {120, 90}, {120, 40}, {130, 40}}, color = {95, 95, 95}));
  connect(reference.steeringFrame, tiePickup.frame_a) annotation(Line(points = {{60, -12}, {70, -12}, {70, 20}, {80, 20}}, color = {95, 95, 95}));
  connect(tiePickup.frame_b, tie.frame_b) annotation(Line(points = {{100, 20}, {160, 20}, {160, 40}, {150, 40}}, color = {95, 95, 95}));
  connect(reference.steeringFrame, wheelCenter.frame_a) annotation(Line(points = {{60, -12}, {70, -12}, {70, -60}, {80, -60}}, color = {95, 95, 95}));
  connect(wheelCenter.frame_b, load.frame_b) annotation(Line(points = {{100, -60}, {110, -60}, {110, -120}, {150, -120}, {150, -100}}, color = {95, 95, 95}));
  connect(reference.lowerFrame_o, lowerBody.frame_a) annotation(Line(points = {{40, -20}, {40, -40}, {30, -40}, {30, -70}}, color = {95, 95, 95}));
  connect(reference.upperFrame_o, upperBody.frame_a) annotation(Line(points = {{40, 20}, {40, 40}, {30, 40}, {30, 70}}, color = {95, 95, 95}));
  connect(reference.steeringFrame, upright.frame_a) annotation(Line(points = {{60, -12}, {120, -12}, {120, -40}, {130, -40}}, color = {95, 95, 95}));
  connect(
    candidateMotion.flange,
    candidate.axis) annotation(Line(visible = prescribed, points = {{-200, 70}, {-180, 70}, {-180, 0}, {-160, 0}}, color = {95, 95, 95}));
  connect(
    referenceMotion.flange,
    reference.drive) annotation(Line(visible = prescribed, points = {{0, 90}, {10, 90}, {10, 0}, {20, 0}}, color = {95, 95, 95}));
  connect(
    candidateDrive.flange,
    candidate.axis) annotation(Line(visible = not prescribed, points = {{-200, 110}, {-180, 110}, {-180, 0}, {-160, 0}}, color = {95, 95, 95}));
  connect(
    referenceDrive.flange,
    reference.drive) annotation(Line(visible = not prescribed, points = {{0, 130}, {-30, 130}, {-30, 0}, {20, 0}}, color = {95, 95, 95}));

  if prescribed then
    candidateMotion.phi_ref = command;
    referenceMotion.phi_ref = command;
  else
    candidateDrive.tau = -100*candidate.q-2*candidate.w+3*sin(5*time);
    referenceDrive.tau = -100*reference.lowerJoint_i.phi-2*reference.lowerJoint_i.w+3*sin(5*time);
  end if;
  candidate.force = force;
  candidate.moment = moment;
  load.force = force;
  load.torque = moment;
  referenceForce = lower.frame_b.f+upper.frame_b.f+rackMount.frame_b.f;
  referenceMoment = lower.frame_b.t+upper.frame_b.t+rackMount.frame_b.t
    +cross(lower.r, lower.frame_b.f)+cross(upper.r, upper.frame_b.f)+cross(rack, rackMount.frame_b.f);
  centerVelocity[1, :] = lowerBody.v_0+Frames.resolve1(lowerBody.frame_a.R, cross(lowerBody.w_a, lowerBody.r_CM));
  centerVelocity[2, :] = upperBody.v_0+Frames.resolve1(upperBody.frame_a.R, cross(upperBody.w_a, upperBody.r_CM));
  centerVelocity[3, :] = upright.v_0+Frames.resolve1(upright.frame_a.R, cross(upright.w_a, upright.r_CM));
  referenceEnergy = 0.5*lowerBody.m*(centerVelocity[1, :]*centerVelocity[1, :])+0.5*lowerBody.w_a*(lowerBody.I*lowerBody.w_a)
    +0.5*upperBody.m*(centerVelocity[2, :]*centerVelocity[2, :])+0.5*upperBody.w_a*(upperBody.I*upperBody.w_a)
    +0.5*upright.m*(centerVelocity[3, :]*centerVelocity[3, :])+0.5*upright.w_a*(upright.I*upright.w_a)
    +tie.kineticEnergy;
  torqueError = candidate.axis.tau-reference.lowerJoint_i.axis.tau;
  coordinateError = candidate.q-reference.lowerJoint_i.phi;
  speedError = candidate.w-reference.lowerJoint_i.w;
  wheelError = candidate.wheel[:, 1]-wheelCenter.frame_b.r_0;
  rotationError = candidate.rotation[3, :, :, 1]-transpose(reference.steeringFrame.R.T);
  forceError = candidate.forceOnBase-referenceForce;
  momentError = candidate.momentOnBase-referenceMoment;
  energyError = candidate.kineticEnergy-referenceEnergy;
  der(suppliedWork) = candidate.axis.tau*candidate.w+force*(candidate.wheel[:, 2]*candidate.w)+moment*candidate.omega[3, :];
  energyBalance = candidate.kineticEnergy+candidate.potentialEnergy-initialEnergy-suppliedWork;
  annotation(Diagram(coordinateSystem(extent = {{-240, -180}, {240, 180}}, preserveAspectRatio = true)), experiment(StopTime = 1, Tolerance = 1e-8, Interval = 0.002), Documentation(info = "<html><p>Existing constrained corner versus explicit independent-coordinate inertia assembly. Prescribed motion exercises inverse dynamics and total chassis reactions. Independent torque-driven motion exercises forward dynamics. Both retain all four body inertias and use identical calibration.</p></html>"));
end TestFixedBaseCorner;
