within BobLibTest.Chassis.Internal.Lite;
model VehicleGeometryReference "Native bulk geometry compared with Modelica analytical equations"

  parameter BobLib.Records.VehicleDefn.EVBatInvMotDiff_DWBCStabar_DWBCStabarRecord pVehicle "Source calibration";
  Real q[6] = {0.08*sin(3*time), -0.06*cos(4*time), 0.07*sin(5*time), -0.04*cos(6*time),
    0.05*sin(7*time), 0.005*sin(4*time)};
  BobLib.Chassis.Internal.Lite.VehicleData candidate;
  BobLib.Chassis.Internal.Lite.VehicleData reference;
  Real massError[17];
  Real inertiaError[17, 3, 3];
  Real positionError[17, 3];
  Real rotationError[17, 3, 3];
  Real linearJacobianError[17, 3, 6];
  Real angularJacobianError[17, 3, 6];
  Real velocityError[17, 3];
  Real omegaError[17, 3];
  Real linearBiasError[17, 3];
  Real angularBiasError[17, 3];
  Real wheelError[4, 3];

algorithm
  candidate := BobLib.Chassis.Internal.Lite.vehicleKinematics(pVehicle.chassis.frame,
    {pVehicle.chassis.frontAxle.geometry, pVehicle.chassis.rearAxle.geometry},
    {pVehicle.chassis.frontAxle.masses, pVehicle.chassis.rearAxle.masses},
    {pVehicle.chassis.frontAxle.steering.leftPickup, pVehicle.chassis.rearAxle.steering.leftPickup}, q, der(q));
  reference := BobLib.Chassis.Internal.Lite.vehicleKinematicsModelica(pVehicle.chassis.frame,
    {pVehicle.chassis.frontAxle.geometry, pVehicle.chassis.rearAxle.geometry},
    {pVehicle.chassis.frontAxle.masses, pVehicle.chassis.rearAxle.masses},
    {pVehicle.chassis.frontAxle.steering.leftPickup, pVehicle.chassis.rearAxle.steering.leftPickup}, q, der(q));

equation
  massError = candidate.mass-reference.mass;
  inertiaError = candidate.inertia-reference.inertia;
  positionError = candidate.position-reference.position;
  rotationError = candidate.rotation-reference.rotation;
  linearJacobianError = candidate.linearJacobian-reference.linearJacobian;
  angularJacobianError = candidate.angularJacobian-reference.angularJacobian;
  velocityError = candidate.velocity-reference.velocity;
  omegaError = candidate.omega-reference.omega;
  linearBiasError = candidate.linearBias-reference.linearBias;
  angularBiasError = candidate.angularBias-reference.angularBias;
  wheelError = candidate.wheel-reference.wheel;
end VehicleGeometryReference;
