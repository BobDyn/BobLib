within BobLibTest.Chassis.Internal.Lite;
model TestMechanism "Free-fall invariance of the coupled vehicle"

  import Modelica.Mechanics.MultiBody.Frames;
  parameter BobLib.Records.VehicleDefn.EVBatInvMotDiff_DWBCStabar_DWBCStabarRecord pVehicle "Vehicle calibration";
  parameter Real stiffness = 0 "Conservative local-coordinate spring rates in newton metres per radian";

  BobLib.Chassis.Internal.Lite.Mechanism vehicle(pChassis = pVehicle.chassis,
    initialCoordinates = {0.02, -0.03, 0.04, -0.02, 0.01},
    initialAngles = {0.07, -0.1, 0.2}, initialVelocity = {15, 2, 1})
    annotation(Placement(transformation(origin = {0, 0}, extent = {{-30, -20}, {30, 20}})));
  Real positionError[3];
  Real coordinateError[5];
  Real angularVelocityError[3];
  Real bodyVelocity[17, 3];
  Real bodyOmega[17, 3];
  Real energy;
  Real energyError;
  Real momentum[3];
  Real momentumError[3];
  parameter Real initialEnergy(fixed = false) "Initial total energy in joules";
  parameter Real initialMomentum[3](each fixed = false) "Initial world linear momentum";

initial equation
  initialEnergy = energy;
  initialMomentum = momentum;

equation
  vehicle.rackPosition = 0.003;
  vehicle.rackVelocity = 0;
  vehicle.rackAcceleration = 0;
  vehicle.force = zeros(17, 3);
  vehicle.moment = zeros(17, 3);
  vehicle.generalizedForce = -stiffness*vehicle.q;
  positionError = vehicle.position-vehicle.initialPosition-vehicle.initialVelocity*time
    -0.5*vehicle.gravity*time^2;
  coordinateError = vehicle.q-vehicle.initialCoordinates;
  angularVelocityError = vehicle.omega;
  for i in 1:17 loop
    bodyVelocity[i, :] = vehicle.velocity+cross(vehicle.omega, vehicle.data.position[i, :])+vehicle.data.velocity[i, :];
    bodyOmega[i, :] = transpose(vehicle.data.rotation[i, :, :])*(vehicle.omega+vehicle.data.omega[i, :]);
  end for;
  energy = sum({0.5*vehicle.data.mass[i]*(bodyVelocity[i, :]*bodyVelocity[i, :])
    +0.5*bodyOmega[i, :]*(vehicle.data.inertia[i, :, :]*bodyOmega[i, :])
    -vehicle.data.mass[i]*(vehicle.gravity*(vehicle.position+Frames.resolve1(vehicle.orientation, vehicle.data.position[i, :]))) for i in 1:17})
    +0.5*stiffness*(vehicle.q*vehicle.q);
  energyError = energy-initialEnergy;
  momentum = Frames.resolve1(
    vehicle.orientation,
    {sum({vehicle.data.mass[i]*bodyVelocity[i, j] for i in 1:17}) for j in 1:3});
  momentumError = momentum-initialMomentum-sum(vehicle.data.mass)*vehicle.gravity*time;
  annotation(experiment(StopTime = 1, Tolerance = 1e-9, Interval = 0.002));
end TestMechanism;
