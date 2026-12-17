within BobLib.Chassis.Internal.MinimalCoordinates;

model FixedBaseCorner "Independent lower-arm coordinate with fixed chassis and fixed rack"

  import Modelica.Units.SI;

  parameter BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.DoubleWishbone.WishboneUprightLoopRecord pGeometry
    "Corner hardpoints in reference chassis axes" annotation(Dialog(group = "Calibration"));
  parameter BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.AxleMassRecord pMasses
    "Upper arm, lower arm, upright and tie-rod mass properties" annotation(Dialog(group = "Calibration"));
  parameter SI.Position rack[3] "Fixed inboard tie-rod pickup in reference chassis axes" annotation(Dialog(group = "Calibration"));
  parameter Real tieAxis[3] = {1, 0, 0} "First tie-rod universal axis in chassis coordinates" annotation(Dialog(group = "Calibration"));
  parameter SI.Acceleration gravity[3] = {0, 0, -9.80665} "Uniform gravity in fixed chassis coordinates" annotation(Dialog(group = "Operating settings"));

  Modelica.Mechanics.Rotational.Interfaces.Flange_a axis "Torque applied about the lower-arm pivot axis" annotation(Placement(transformation(origin = {-100, 0}, extent = {{-10, -10}, {10, 10}})));

  Modelica.Blocks.Interfaces.RealInput force[3](each unit = "N") "Force applied at wheel center in fixed chassis coordinates";

  Modelica.Blocks.Interfaces.RealInput moment[3](each unit = "N.m") "Free moment applied to upright in fixed chassis coordinates";
  SI.Angle q "Lower-arm rotation from reference geometry";
  SI.AngularVelocity w "Lower-arm angular speed";
  SI.AngularAcceleration a "Lower-arm angular acceleration";
  SI.Inertia effectiveInertia "Generalized inertia including all four rigid bodies";
  SI.Torque velocityBias "Generalized velocity-dependent inertial torque";
  SI.Torque gravityTorque "Generalized gravity torque";
  SI.Energy kineticEnergy "Total kinetic energy of all four rigid bodies";
  SI.Energy potentialEnergy "Gravitational potential relative to chassis origin";
  SI.Force forceOnBase[3] "Combined load on chassis including actuator support";
  SI.Torque momentOnBase[3] "Combined moment on chassis about its origin including actuator support";
  Real position[4, 3, 3] "CG positions and coordinate derivatives";
  Real rotation[4, 3, 3, 3] "Body-to-chassis rotations and coordinate derivatives";
  Real wheel[3, 3] "Wheel-center position and coordinate derivatives";
  Real angularJacobian[4, 3] "Angular velocity per unit lower-arm speed in chassis axes";
  Real angularDerivative[4, 3] "Coordinate derivative of angularJacobian";
  SI.Velocity velocity[4, 3] "CG velocities in chassis axes";
  SI.Acceleration acceleration[4, 3] "CG accelerations in chassis axes";
  SI.AngularVelocity omega[4, 3] "Body angular velocities in chassis axes";
  SI.Torque inertialTorque[4, 3] "Inertial moments about each CG in chassis axes";

protected
  final parameter SI.Mass masses[4] = {pMasses.lcaMass.m, pMasses.ucaMass.m, pMasses.unsprungMass.m, pMasses.tieMass.m}
    "Rigid body masses in lower/upper/upright/tie order";
  final parameter SI.Position centers[4, 3] = {pMasses.lcaMass.rCM, pMasses.ucaMass.rCM, pMasses.unsprungMass.rCM, pMasses.tieMass.rCM}
    "Reference CG positions in chassis axes";
  final parameter SI.Inertia tensors[4, 3, 3] = {pMasses.lcaMass.inertia, pMasses.ucaMass.inertia, pMasses.unsprungMass.inertia, pMasses.tieMass.inertia}
    "Reference CG inertia tensors in chassis axes";
  SI.Inertia inertia[4, 3, 3];
  Real skewOmega[4, 3, 3];
  Real skewDerivative[4, 3, 3];
  SI.Inertia generalizedInertia[1, 1];
  SI.Torque bias[1];
  SI.Torque weight[1];
  SI.Force bodyBaseForce[4, 3];
  SI.Torque bodyBaseMoment[4, 3];
  SI.Torque appliedMoment[3];

algorithm

  // Keep tuple outputs and scalar extraction together for OMC 1.27 array alias elimination.
  (generalizedInertia, bias, weight) := BobLib.Utilities.Mechanics.Functions.projectRigidBodies(
    masses, inertia, {matrix(position[i, :, 2]) for i in 1:4}, {matrix(angularJacobian[i, :]) for i in 1:4},
    omega, position[:, :, 3]*w^2, angularDerivative*w^2, {masses[i]*gravity for i in 1:4});
  effectiveInertia := generalizedInertia[1, 1];
  velocityBias := bias[1];
  gravityTorque := weight[1];

equation
  q = axis.phi;
  w = der(q);
  a = der(w);
  (position, rotation, wheel) = Geometry.corner(q, pGeometry, rack, centers, tieAxis);
  for i in 1:4 loop
    inertia[i, :, :] = rotation[i, :, :, 1]*tensors[i, :, :]*transpose(rotation[i, :, :, 1]);
    skewOmega[i, :, :] = rotation[i, :, :, 2]*transpose(rotation[i, :, :, 1]);
    skewDerivative[i, :, :] = rotation[i, :, :, 3]*transpose(rotation[i, :, :, 1]) + rotation[i, :, :, 2]*transpose(rotation[i, :, :, 2]);
    angularJacobian[i, :] = {skewOmega[i, 3, 2], skewOmega[i, 1, 3], skewOmega[i, 2, 1]};
    angularDerivative[i, :] = {skewDerivative[i, 3, 2], skewDerivative[i, 1, 3], skewDerivative[i, 2, 1]};
    velocity[i, :] = position[i, :, 2]*w;
    acceleration[i, :] = position[i, :, 2]*a + position[i, :, 3]*w^2;
    omega[i, :] = angularJacobian[i, :]*w;
    inertialTorque[i, :] = inertia[i, :, :]*(angularJacobian[i, :]*a + angularDerivative[i, :]*w^2) + cross(omega[i, :], inertia[i, :, :]*omega[i, :]);
    bodyBaseForce[i, :] = masses[i]*(gravity - acceleration[i, :]);
    bodyBaseMoment[i, :] = cross(position[i, :, 1], bodyBaseForce[i, :]) - inertialTorque[i, :];
  end for;
  assert(effectiveInertia > 0, "Corner requires positive generalized inertia");
  effectiveInertia*a + velocityBias = axis.tau + gravityTorque + wheel[:, 2]*force + angularJacobian[3, :]*moment;
  kineticEnergy = 0.5*effectiveInertia*w^2;
  potentialEnergy = -sum({masses[i]*(position[i, :, 1]*gravity) for i in 1:4});
  appliedMoment = cross(wheel[:, 1], force) + moment;
  for j in 1:3 loop
    forceOnBase[j] = sum(bodyBaseForce[:, j]) + force[j];
    momentOnBase[j] = sum(bodyBaseMoment[:, j]) + appliedMoment[j];
  end for;
  annotation(Documentation(info = "<html><p>Experimental fixed-base, fixed-rack corner. One lower-arm coordinate retains lower-arm, upper-arm, upright and tie-rod inertia, gravity and arbitrary wheel-center forces and upright moments. The tie rod uses the same universal-spherical orientation convention as Components.Rod. Actuation springs, wheel spin, tire states, moving-base dynamics and steering dynamics are outside this component. No lookup tables or numerical derivative approximations are used. Reaction outputs include the support of the lower-arm actuator and are expressed at the fixed chassis origin.</p></html>"));
end FixedBaseCorner;
