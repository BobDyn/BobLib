within BobLib.Chassis.Internal.MinimalCoordinates;
model MovingCorner "Projected suspension bodies with moving chassis and rack"

  import Modelica.Units.SI;
  import Modelica.Mechanics.MultiBody.Frames;
  parameter BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.DoubleWishbone.WishboneUprightLoopRecord pGeometry "Reference hardpoints in design axes";
  parameter BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.AxleMassRecord pMasses "Reference body masses and CG inertia tensors";
  parameter SI.Position rack[3] "Neutral inboard tie pickup in design axes";
  parameter SI.Position origin[3] "Mount frame origin in design axes";
  parameter Boolean quasiStatic = false "Omit suspension inertia and gravity for equilibrium rigs" annotation(choices(checkBox = true));
  parameter Boolean fixInitialAngle = false "Fix the initial lower-arm coordinate" annotation(choices(checkBox = true));
  parameter Boolean fixInitialSpeed = false "Fix the initial lower-arm speed to zero" annotation(choices(checkBox = true));
  parameter SI.Angle initialAngle = 0 "Initial lower-arm coordinate";
  outer Modelica.Mechanics.MultiBody.World world;
  Modelica.Mechanics.MultiBody.Interfaces.Frame_a mountFrame annotation(Placement(transformation(origin = {-100, 0}, extent = {{-16, -16}, {16, 16}})));
  Modelica.Mechanics.MultiBody.Interfaces.Frame_a rackFrame annotation(Placement(transformation(origin = {-100, 80}, extent = {{-16, -16}, {16, 16}})));
  Modelica.Mechanics.MultiBody.Interfaces.Frame_b lowerFrame annotation(Placement(transformation(origin = {100, -60}, extent = {{-16, -16}, {16, 16}})));
  Modelica.Mechanics.MultiBody.Interfaces.Frame_b upperFrame annotation(Placement(transformation(origin = {100, 60}, extent = {{-16, -16}, {16, 16}})));
  Modelica.Mechanics.MultiBody.Interfaces.Frame_b uprightFrame annotation(Placement(transformation(origin = {100, 0}, extent = {{-16, -16}, {16, 16}})));
  Modelica.Mechanics.Rotational.Interfaces.Flange_a axis "Generalized lower-arm drive, with its reaction carried by the mount" annotation(Placement(transformation(origin = {-100, -80}, extent = {{-10, -10}, {10, 10}})));
  SI.Angle q(
    start = initialAngle,
    fixed = fixInitialAngle,
    stateSelect = StateSelect.always) "Independent lower-arm angle";
  SI.AngularVelocity w(
    start = 0,
    fixed = fixInitialSpeed,
    stateSelect = StateSelect.always) "Independent lower-arm speed";
  SI.Position s "Rack displacement along the mount y axis";
  SI.Velocity rackSpeed "Rack speed relative to mount";

protected
  constant SI.Length coordinateLength = 1 "Length scale normalizing translational generalized coordinates";
  final parameter Real centers[4, 3] = {pMasses.lcaMass.rCM, pMasses.ucaMass.rCM, pMasses.unsprungMass.rCM, pMasses.tieMass.rCM} "Reference CG coordinates";
  final parameter SI.Mass masses[4] = if quasiStatic then zeros(4)
    else {pMasses.lcaMass.m, pMasses.ucaMass.m, 0, pMasses.tieMass.m} "Projected body masses, with upright inertia owned by the wheel-stack body";
  final parameter SI.Inertia tensors[4, 3, 3] = if quasiStatic then zeros(4, 3, 3)
    else {pMasses.lcaMass.inertia, pMasses.ucaMass.inertia, zeros(
      3,
      3), pMasses.tieMass.inertia} "CG inertia tensors in reference axes, excluding the externally connected upright";
  final parameter Real portOffsets[3, 3] = {centers[1, :]-pGeometry.lower_o, centers[2, :]-pGeometry.upper_o, centers[3, :]-pGeometry.lower_o} "Vectors from output frame origins to reference body CGs";
  Geometry.Context geometryContext = Geometry.Context(
    pGeometry,
    rack,
    centers,
    {1, 0, 0}) "Initialization-owned geometry calibration";
  Real packed[4, 12];
  Real packedRate[4, 12];
  Real spin[4, 3, 3];
  Real packedQ[4, 12];
  Real packedS[4, 12];
  Real packedBias[4, 12];
  Real rackForce[3];
  Real p[4, 3];
  Real rotation[4, 3, 3];
  Real pq[4, 3];
  Real rq[4, 3, 3];
  Real ps[4, 3];
  Real rs[4, 3, 3];
  Real pb[4, 3];
  Real rb[4, 3, 3];
  Real r[4, 3];
  Real jv[4, 3, 2];
  Real jw[4, 3, 2];
  Real jq[4, 3];
  Real js[4, 3];
  Real skewq[4, 3, 3];
  Real skews[4, 3, 3];
  Real skewb[4, 3, 3];
  Real relativeOmega[4, 3];
  Real rotationRate[4, 3, 3];
  Real velocity[4, 3];
  Real omega[4, 3];
  Real linearBias[4, 3];
  Real angularBias[4, 3];
  Real gravityForce[4, 3];
  Real coupledMass[8, 8];
  Real coupledBias[8];
  Real coupledLoad[8];
  Real acceleration[2];
  Real residual[2];
  Real baseOmega[3];
  Real baseAcceleration[3];
  Real baseAlpha[3];
  Real rackOffset[3];
  Real rackMoment[3];
  Real portPosition[3, 3];
  Real portQ[3, 3];
  Real portS[3, 3];
  Real portForce[3, 3];
  Real portMoment[3, 3];
  Real applied[2];
  Real portTotalMoment[3, 3];

algorithm
  (coupledMass, coupledBias) := BobLib.Utilities.Mechanics.Functions.assembleMovingBodies(
    masses, tensors, rotation, r, jv, jw, omega, linearBias, angularBias, gravityForce);

equation
  q = axis.phi;
  w = der(q);
  rackOffset = Frames.resolve2(mountFrame.R, rackFrame.r_0-mountFrame.r_0);
  s = rackOffset[2]-(rack[2]-origin[2]);
  rackSpeed = der(s);

  // Scalar pose functions retain linear acceleration terms without result-array
  // allocation inside the generated coefficient equations.
  for i in 1:4 loop
    for j in 1:12 loop
      packed[i, j] = Geometry.poseComponent(q, s, geometryContext, i, j);
    end for;
  end for;
  packedQ = Geometry.kinematicsDirection(q, s, pGeometry, rack, centers, {1, 0, 0}, 1, 0);
  packedS = Geometry.kinematicsDirection(q, s, pGeometry, rack, centers, {1, 0, 0}, 0, 1);
  packedBias = Geometry.kinematicsBias(q, s, pGeometry, rack, centers, {1, 0, 0}, w, rackSpeed);

  // Differentiate the pose itself so frame angular acceleration follows the
  // time direction, independently of the unit seeds used for Jacobian columns.
  packedRate = der(packed);
  baseOmega = Frames.angularVelocity2(mountFrame.R);
  baseAcceleration = Frames.resolve2(mountFrame.R, der(der(mountFrame.r_0)));
  baseAlpha = der(baseOmega);
  acceleration[1] = der(w);
  acceleration[2] = der(rackSpeed)/coordinateLength;
  for i in 1:4 loop
    p[i, :] = packed[i, 1:3];
    pq[i, :] = packedQ[i, 1:3];
    ps[i, :] = packedS[i, 1:3];
    pb[i, :] = packedBias[i, 1:3];
    for j in 1:3 loop
      rotation[i, j, :] = packed[i, 3*j+1:3*j+3];
      rq[i, j, :] = packedQ[i, 3*j+1:3*j+3];
      rs[i, j, :] = packedS[i, 3*j+1:3*j+3];
      rb[i, j, :] = packedBias[i, 3*j+1:3*j+3];
    end for;
    r[i, :] = p[i, :]-origin;
    skewq[i, :, :] = rq[i, :, :]*transpose(rotation[i, :, :]);
    skews[i, :, :] = rs[i, :, :]*transpose(rotation[i, :, :]);
    jq[i, :] = {skewq[i, 3, 2], skewq[i, 1, 3], skewq[i, 2, 1]};
    js[i, :] = {skews[i, 3, 2], skews[i, 1, 3], skews[i, 2, 1]};
    for j in 1:3 loop
      rotationRate[i, j, :] = packedRate[i, 3*j+1:3*j+3];
    end for;
    spin[i, :, :] = rotationRate[i, :, :]*transpose(rotation[i, :, :]);
    skewb[i, :, :] = rb[i, :, :]*transpose(rotation[i, :, :])+rotationRate[i, :, :]*transpose(rotationRate[i, :, :]);
    relativeOmega[i, :] = {spin[i, 3, 2], spin[i, 1, 3], spin[i, 2, 1]};
    velocity[i, :] = pq[i, :]*w+ps[i, :]*rackSpeed;
    omega[i, :] = baseOmega+relativeOmega[i, :];
    jv[i, :, 1] = pq[i, :];
    jv[i, :, 2] = coordinateLength*ps[i, :];
    jw[i, :, 1] = jq[i, :];
    jw[i, :, 2] = coordinateLength*js[i, :];
    linearBias[i, :] = cross(baseOmega, cross(baseOmega, r[i, :]))+2*cross(baseOmega, velocity[i, :])+pb[i, :];
    angularBias[i, :] = cross(
      baseOmega,
      relativeOmega[i, :])+{skewb[i, 3, 2], skewb[i, 1, 3], skewb[i, 2, 1]};
    gravityForce[i, :] = masses[i]*Frames.resolve2(
      mountFrame.R,
      world.gravityAcceleration(mountFrame.r_0+Frames.resolve1(mountFrame.R, r[i, :])));
  end for;
  for i in 1:3 loop
    portPosition[i, :] = r[i, :]-rotation[i, :, :]*portOffsets[i, :];
    portQ[i, :] = pq[i, :]-rq[i, :, :]*portOffsets[i, :];
    portS[i, :] = ps[i, :]-rs[i, :, :]*portOffsets[i, :];
    portTotalMoment[i, :] = cross(portPosition[i, :], portForce[i, :])+portMoment[i, :];
  end for;
  applied[1] = sum({portQ[i, :]*portForce[i, :] + jq[i, :]*portMoment[i, :] for i in 1:3});
  applied[2] = coordinateLength*sum({portS[i, :]*portForce[i, :] + js[i, :]*portMoment[i, :] for i in 1:3});
  coupledLoad = coupledMass*cat(1, baseAcceleration, baseAlpha, acceleration)+coupledBias;
  residual = coupledLoad[7:8]-applied;
  residual[1] = axis.tau;
  rackFrame.f = Frames.resolveRelative({0, residual[2]/coordinateLength, 0}, mountFrame.R, rackFrame.R);
  rackFrame.t = zeros(3);
  for j in 1:3 loop
    mountFrame.f[j] = coupledLoad[j]-sum(portForce[:, j])-rackForce[j];
    mountFrame.t[j] = coupledLoad[j+3]-sum(portTotalMoment[:, j])-rackMoment[j];
  end for;
  rackForce = Frames.resolveRelative(rackFrame.f, rackFrame.R, mountFrame.R);
  rackMoment = cross(rackOffset, rackForce);
  Connections.branch(mountFrame.R, lowerFrame.R);
  lowerFrame.r_0 = mountFrame.r_0+Frames.resolve1(mountFrame.R, portPosition[1, :]);
  lowerFrame.R = Frames.absoluteRotation(
    mountFrame.R,
    Frames.from_T(transpose(rotation[1, :, :]), transpose(rotation[1, :, :])*relativeOmega[1, :]));
  portForce[1, :] = Frames.resolveRelative(lowerFrame.f, lowerFrame.R, mountFrame.R);
  portMoment[1, :] = Frames.resolveRelative(lowerFrame.t, lowerFrame.R, mountFrame.R);
  Connections.branch(mountFrame.R, upperFrame.R);
  upperFrame.r_0 = mountFrame.r_0+Frames.resolve1(mountFrame.R, portPosition[2, :]);
  upperFrame.R = Frames.absoluteRotation(
    mountFrame.R,
    Frames.from_T(transpose(rotation[2, :, :]), transpose(rotation[2, :, :])*relativeOmega[2, :]));
  portForce[2, :] = Frames.resolveRelative(upperFrame.f, upperFrame.R, mountFrame.R);
  portMoment[2, :] = Frames.resolveRelative(upperFrame.t, upperFrame.R, mountFrame.R);
  Connections.branch(mountFrame.R, uprightFrame.R);
  uprightFrame.r_0 = mountFrame.r_0+Frames.resolve1(mountFrame.R, portPosition[3, :]);
  uprightFrame.R = Frames.absoluteRotation(
    mountFrame.R,
    Frames.from_T(transpose(rotation[3, :, :]), transpose(rotation[3, :, :])*relativeOmega[3, :]));
  portForce[3, :] = Frames.resolveRelative(uprightFrame.f, uprightFrame.R, mountFrame.R);
  portMoment[3, :] = Frames.resolveRelative(uprightFrame.t, uprightFrame.R, mountFrame.R);
  annotation(Icon(coordinateSystem(extent = {{-100, -100}, {100, 100}}), graphics = {Rectangle(extent = {{-80, 80}, {80, -80}}, lineColor = {95, 95, 95}), Text(extent = {{-80, 30}, {80, -30}}, textString = "%name")}), Diagram(coordinateSystem(extent = {{-100, -100}, {100, 100}})), Documentation(info = "<html><p>Independent lower-arm and rack coordinates eliminate wishbone and tie-rod closure constraints. Moving-base transport, gyroscopic terms and cross-coordinate inertia are retained. The upper arm, lower arm and tie rod contribute projected inertia. Upright inertia remains on the external wheel stack so wheel compliance retains its original mass ownership. Frame loads project by virtual work, with the rack force and mount wrench sharing one resultant.</p></html>"));
end MovingCorner;
