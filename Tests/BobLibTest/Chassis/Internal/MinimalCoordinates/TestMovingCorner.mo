within BobLibTest.Chassis.Internal.MinimalCoordinates;

model TestMovingCorner "Compare moving-base and steering projection against constrained MBD"

  model PrescribedBase

    Modelica.Mechanics.MultiBody.Interfaces.Frame_b frame_b annotation(Placement(transformation(origin = {100, 0}, extent = {{-16, -16}, {16, 16}})));
    Real angles[3] = {0.06*sin(7*time), 0.04*sin(3*time), 0.08*sin(2*time)};

  equation
    Connections.root(frame_b.R);
    frame_b.r_0 = {0.02*sin(3*time), 0.03*sin(4*time), 0.04*sin(5*time)};
    frame_b.R = Modelica.Mechanics.MultiBody.Frames.axesRotations({1, 2, 3}, angles, der(angles));
  end PrescribedBase;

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
  BobLib.Chassis.Internal.MinimalCoordinates.MovingCorner candidate(pGeometry = pGeometry, pMasses = pMasses, rack = rack, origin = zeros(3),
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
  Modelica.Mechanics.MultiBody.Parts.FixedTranslation lower(
    r = (pGeometry.lowerFore_i+pGeometry.lowerAft_i)/2,
    animation = false) annotation(Placement(transformation(origin = {-10, -30}, extent = {{-10, -10}, {10, 10}})));
  Modelica.Mechanics.MultiBody.Parts.FixedTranslation upper(
    r = (pGeometry.upperFore_i+pGeometry.upperAft_i)/2,
    animation = false) annotation(Placement(transformation(origin = {-10, 30}, extent = {{-10, -10}, {10, 10}})));
  Modelica.Mechanics.MultiBody.Parts.FixedTranslation rackMount(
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
  SI.Torque torqueError;
  SI.Position wheelError[3];
  SI.Force forceError[3];
  SI.Torque momentError[3];
  SI.Force rackForceError;
  Real rotationError[3, 3];
  SI.Angle coordinateError;
  SI.AngularVelocity speedError;
  PrescribedBase base
    annotation(Placement(transformation(origin = {-180, -150}, extent = {{-10, -10}, {10, 10}})));
  Modelica.Mechanics.MultiBody.Joints.Prismatic steering(n = {0, 1, 0}, useAxisFlange = true, animation = false)
    annotation(Placement(transformation(origin = {190, 110}, extent = {{-10, -10}, {10, 10}})));
  Modelica.Mechanics.Translational.Sources.Position rackMotion(exact = true) annotation(Placement(transformation(origin = {160, 145}, extent = {{-10, -10}, {10, 10}})));
  Modelica.Mechanics.MultiBody.Parts.FixedTranslation candidateWheel(
    r = pGeometry.wheelCenter-pGeometry.lower_o,
    animation = false)
    annotation(Placement(transformation(origin = {-100, -60}, extent = {{-10, -10}, {10, 10}})));
  Modelica.Mechanics.MultiBody.Parts.Body candidateUpright(m = pMasses.unsprungMass.m, r_CM = pMasses.unsprungMass.rCM-pGeometry.lower_o,
    I_11 = pMasses.unsprungMass.inertia[1, 1], I_22 = pMasses.unsprungMass.inertia[2, 2], I_33 = pMasses.unsprungMass.inertia[3, 3],
    I_21 = pMasses.unsprungMass.inertia[2, 1], I_31 = pMasses.unsprungMass.inertia[3, 1], I_32 = pMasses.unsprungMass.inertia[3, 2], animation = false)
    annotation(Placement(transformation(origin = {-60, -40}, extent = {{-10, -10}, {10, 10}})));
  Modelica.Mechanics.MultiBody.Forces.WorldForceAndTorque candidateLoad(
    resolveInFrame = Modelica.Mechanics.MultiBody.Types.ResolveInFrameB.world,
    animation = false)
    annotation(Placement(transformation(origin = {-60, -100}, extent = {{-10, -10}, {10, 10}})));

  Real kernelPosition[4, 3, 3];
  Real modelicaPosition[4, 3, 3];
  Real kernelRotation[4, 3, 3, 3];
  Real modelicaRotation[4, 3, 3, 3];
  Real kernelWheel[3, 3];
  Real modelicaWheel[3, 3];
  Real geometryPositionError[4, 3, 3];
  Real geometryRotationError[4, 3, 3, 3];
  Real geometryWheelError[3, 3];

algorithm
  (kernelPosition, kernelRotation, kernelWheel):=BobLib.Chassis.Internal.MinimalCoordinates.Geometry.cornerJet(
    {candidate.q, candidate.w, der(candidate.w)}, pGeometry, rack,
    {pMasses.lcaMass.rCM, pMasses.ucaMass.rCM, pMasses.unsprungMass.rCM, pMasses.tieMass.rCM}, {1, 0, 0},
    {{0, 0, 0}, {steering.s, steering.v, steering.a}, {0, 0, 0}});
(
    modelicaPosition,
    modelicaRotation,
    modelicaWheel):=BobLib.Chassis.Internal.MinimalCoordinates.Geometry.cornerJetModelica(
    {candidate.q, candidate.w, der(candidate.w)}, pGeometry, rack,
    {pMasses.lcaMass.rCM, pMasses.ucaMass.rCM, pMasses.unsprungMass.rCM, pMasses.tieMass.rCM}, {1, 0, 0},
    {{0, 0, 0}, {steering.s, steering.v, steering.a}, {0, 0, 0}});

equation
  geometryPositionError = kernelPosition-modelicaPosition;
  geometryRotationError = kernelRotation-modelicaRotation;
  geometryWheelError = kernelWheel-modelicaWheel;

  connect(lower.frame_b, reference.lowerFrame_i) annotation(Line(points = {{0, -30}, {10, -30}, {10, -12}, {20, -12}}, color = {95, 95, 95}));
  connect(upper.frame_b, reference.upperFrame_i) annotation(Line(points = {{0, 30}, {10, 30}, {10, 12}, {20, 12}}, color = {95, 95, 95}));
  connect(steering.frame_b, tie.frame_a) annotation(Line(points = {{210, 40}, {220, 40}, {220, 90}, {120, 90}, {120, 40}, {130, 40}}, color = {95, 95, 95}));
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
  candidateLoad.force = force;
  candidateLoad.torque = moment;
  load.force = force;
  load.torque = moment;

  connect(base.frame_b, lower.frame_a) annotation(Line(points = {{-170, -150}, {-20, -150}, {-20, -30}}));
  connect(base.frame_b, upper.frame_a) annotation(Line(points = {{-170, -150}, {-30, -150}, {-30, 30}, {-20, 30}}));
  connect(base.frame_b, rackMount.frame_a) annotation(Line(points = {{-170, -150}, {230, -150}, {230, 80}, {190, 80}, {190, 40}}));
  connect(rackMount.frame_b, steering.frame_a) annotation(Line(points = {{210, 40}, {230, 40}, {230, 130}, {180, 130}, {180, 110}}));
  connect(base.frame_b, candidate.mountFrame) annotation(Line(points = {{-170, -150}, {-170, 0}, {-160, 0}}));
  connect(steering.frame_b, candidate.rackFrame) annotation(Line(points = {{200, 110}, {225, 110}, {225, 160}, {-170, 160}, {-170, 8}, {-160, 8}}));
  connect(candidate.uprightFrame, candidateWheel.frame_a) annotation(Line(points = {{-140, 0}, {-110, 0}, {-110, -60}}));
  connect(candidate.uprightFrame, candidateUpright.frame_a) annotation(Line(points = {{-140, 0}, {-70, 0}, {-70, -40}}));
  connect(candidateWheel.frame_b, candidateLoad.frame_b) annotation(Line(points = {{-90, -60}, {-50, -60}, {-50, -100}}));

  rackMotion.s_ref = 0.004*sin(5*time);
  connect(rackMotion.flange, steering.axis) annotation(Line(points = {{170, 145}, {175, 145}, {175, 116}, {198, 116}}));
  referenceForce = lower.frame_b.f+upper.frame_b.f-tie.frame_a.f;
  referenceMoment = lower.frame_b.t+upper.frame_b.t-tie.frame_a.t+
    cross(lower.r, lower.frame_b.f)+cross(upper.r, upper.frame_b.f)-cross(rack+{0, steering.s, 0}, tie.frame_a.f);
  torqueError = candidate.axis.tau-reference.lowerJoint_i.axis.tau;
  rackForceError = candidate.rackFrame.f[2]-tie.frame_a.f[2];
  coordinateError = candidate.q-reference.lowerJoint_i.phi;
  speedError = candidate.w-reference.lowerJoint_i.w;
  wheelError = candidateWheel.frame_b.r_0-wheelCenter.frame_b.r_0;
  rotationError = candidate.uprightFrame.R.T-reference.steeringFrame.R.T;
  forceError = candidate.mountFrame.f+candidate.rackFrame.f+referenceForce;
  momentError = candidate.mountFrame.t+cross(rack+{0, steering.s, 0}, candidate.rackFrame.f)+referenceMoment;
  annotation(Diagram(coordinateSystem(extent = {{-240, -180}, {240, 180}}, preserveAspectRatio = true)), experiment(StopTime = 1, Tolerance = 1e-9, Interval = 0.002), Documentation(info = "<html><p>Matched prescribed or independently integrated corners under chassis translation, rotation and rack motion. Both retain upper-arm, lower-arm, upright and tie-rod inertia. Output errors cover poses, generalized drive torque, rack force and combined mount reactions.</p></html>"));
end TestMovingCorner;
