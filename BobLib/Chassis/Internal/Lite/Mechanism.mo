within BobLib.Chassis.Internal.Lite;
model Mechanism "Directly assembled sprung body, suspension and chassis torsion dynamics"

  import Modelica.Mechanics.MultiBody.Frames;
  parameter Boolean implicitCoupling = false "Expose linear mass balance for connected inertias and constraints" annotation(choices(checkBox = true), Evaluate = true);
  replaceable record ChassisRecord = BobLib.Records.VehicleRecord.Chassis.ChassisRecord
    constrainedby BobLib.Records.VehicleRecord.Chassis.ChassisRecord;
  parameter ChassisRecord pChassis "Frame and axle calibration";
  parameter Real initialPosition[3] = pChassis.frame.mass.rCM "Initial sprung CG position in world axes, metres";
  parameter Real initialAngles[3] = zeros(3) "Initial XYZ orientation angles, radians";
  parameter Real initialVelocity[3] = zeros(3) "Initial sprung CG velocity in world axes, metres per second";
  parameter Real initialCoordinates[5] = zeros(5) "Four lower-arm angles and rear-frame roll relative to the sprung frame, radians";
  input Real rackPosition "Front rack displacement in metres";
  input Real rackVelocity "Front rack velocity in metres per second";
  input Real rackAcceleration "Front rack acceleration in metres per second squared";
  input Real force[17, 3] "Applied body CG forces in sprung axes, newtons";
  input Real moment[17, 3] "Applied body CG moments in sprung axes, newton metres";
  input Real generalizedForce[5] "Four lower-arm torques and rear-frame torsion torque, newton metres";
  input Real gravity[3] = {0, 0, -9.80665} "Gravity acceleration in world axes";
  output Real position[3](start = initialPosition, each fixed = true) "Sprung CG position in world axes";
  output Real angles[3](start = initialAngles, each fixed = true) "XYZ orientation angles";
  output Real velocity[3] "Sprung CG velocity in sprung axes";
  output Real omega[3](each start = 0, each fixed = true) "Sprung angular velocity in sprung axes";
  output Real q[5](start = initialCoordinates, each fixed = true) "Lower-arm coordinates and rear-frame roll";
  output Real qd[5](each start = 0, each fixed = true) "Local coordinate rates";
  output Real acceleration[11] "Absolute base translation, base rotation and local coordinate accelerations";
  output Real rackForce "Rack actuator force required for the prescribed motion";
  output VehicleData data;
  Frames.Orientation orientation "World axes to sprung axes";

protected
  final parameter Real sourceGeometry[2, 8, 3] = {
    {pChassis.frontAxle.geometry.lowerFore_i, pChassis.frontAxle.geometry.lowerAft_i, pChassis.frontAxle.geometry.upperFore_i, pChassis.frontAxle.geometry.upperAft_i, pChassis.frontAxle.geometry.lower_o, pChassis.frontAxle.geometry.upper_o, pChassis.frontAxle.geometry.tie_o, pChassis.frontAxle.geometry.wheelCenter},
    {pChassis.rearAxle.geometry.lowerFore_i, pChassis.rearAxle.geometry.lowerAft_i, pChassis.rearAxle.geometry.upperFore_i, pChassis.rearAxle.geometry.upperAft_i, pChassis.rearAxle.geometry.lower_o, pChassis.rearAxle.geometry.upper_o, pChassis.rearAxle.geometry.tie_o, pChassis.rearAxle.geometry.wheelCenter}}
    "Left reference hardpoints for each axle, prepared from calibration";
  final parameter Real sourceCenters[2, 4, 3] = {
    {pChassis.frontAxle.masses.lcaMass.rCM, pChassis.frontAxle.masses.ucaMass.rCM, pChassis.frontAxle.masses.unsprungMass.rCM, pChassis.frontAxle.masses.tieMass.rCM},
    {pChassis.rearAxle.masses.lcaMass.rCM, pChassis.rearAxle.masses.ucaMass.rCM, pChassis.rearAxle.masses.unsprungMass.rCM, pChassis.rearAxle.masses.tieMass.rCM}}
    "Left reference body centres of mass for each axle";
  final parameter Real sourceMass[9] = {pChassis.frame.mass.m, pChassis.frontAxle.masses.lcaMass.m, pChassis.frontAxle.masses.ucaMass.m, pChassis.frontAxle.masses.unsprungMass.m, pChassis.frontAxle.masses.tieMass.m, pChassis.rearAxle.masses.lcaMass.m, pChassis.rearAxle.masses.ucaMass.m, pChassis.rearAxle.masses.unsprungMass.m, pChassis.rearAxle.masses.tieMass.m}
    "Sprung mass followed by the four left reference body masses per axle";
  final parameter Real sourceInertia[9, 3, 3] = {pChassis.frame.mass.inertia, pChassis.frontAxle.masses.lcaMass.inertia, pChassis.frontAxle.masses.ucaMass.inertia, pChassis.frontAxle.masses.unsprungMass.inertia, pChassis.frontAxle.masses.tieMass.inertia, pChassis.rearAxle.masses.lcaMass.inertia, pChassis.rearAxle.masses.ucaMass.inertia, pChassis.rearAxle.masses.unsprungMass.inertia, pChassis.rearAxle.masses.tieMass.inertia}
    "Body inertia tensors corresponding to sourceMass in their local axes";
  final parameter Real sourceRack[2, 3] = {pChassis.frontAxle.steering.leftPickup, pChassis.rearAxle.steering.leftPickup}
    "Neutral left rack pickups for the front and rear axles";
  Real massMatrix[12, 12];
  Real bias[12];
  Real externalLoad[12];

initial equation
  velocity = Frames.resolve2(orientation, initialVelocity);

equation
  (data.mass, data.inertia, data.position, data.rotation, data.linearJacobian,
    data.angularJacobian, data.velocity, data.omega, data.linearBias,
    data.angularBias, data.wheel) = nativeVehicleKinematics(pChassis.frame.mass.rCM,
      (pChassis.frame.frontReference+pChassis.frame.rearReference)/2,
      sourceMass, sourceInertia, sourceGeometry, sourceCenters, sourceRack,
      cat(1, q, {rackPosition}), cat(1, qd, {rackVelocity}));

algorithm
  (massMatrix, bias) := vehicleTerms(data, omega, Frames.resolve2(orientation, gravity),
    if implicitCoupling then zeros(17, 3) else force,
    if implicitCoupling then zeros(17, 3) else moment);

equation
  if implicitCoupling then
    for j in 1:3 loop
      externalLoad[j] = sum(force[:, j]);
      externalLoad[j+3] = sum({(data.position[i, mod(j, 3)+1]*force[i, mod(j+1, 3)+1]-data.position[i, mod(j+1, 3)+1]*force[i, mod(j, 3)+1])+moment[i, j] for i in 1:17});
    end for;
    for j in 1:6 loop
      externalLoad[j+6] = sum({data.linearJacobian[i, :, j]*force[i, :]+data.angularJacobian[i, :, j]*moment[i, :] for i in 1:17});
    end for;
    massMatrix*cat(
      1,
      acceleration,
      {rackAcceleration}) = cat(1, zeros(6), generalizedForce, {rackForce})+externalLoad-bias;
  else
    externalLoad = zeros(12);
    acceleration = Modelica.Math.Matrices.solve(massMatrix[1:11, 1:11],
      cat(1, zeros(6), generalizedForce)-bias[1:11]-massMatrix[1:11, 12]*rackAcceleration);
    rackForce = massMatrix[12, 1:11]*acceleration+massMatrix[12, 12]*rackAcceleration+bias[12];
  end if;
  orientation = Frames.axesRotations({1, 2, 3}, angles, der(angles));
  omega = Frames.angularVelocity2(orientation);
  der(position) = Frames.resolve1(orientation, velocity);
  der(velocity) = acceleration[1:3]-cross(omega, velocity);
  der(omega) = acceleration[4:6];
  der(q) = qd;
  der(qd) = acceleration[7:11];
  assert(abs(cos(angles[2]))>0.05, "Lite mechanism reached the XYZ orientation chart limit");
  annotation(Icon(graphics = {Rectangle(extent = {{-80, 40}, {80, -40}}, lineColor = {95, 95, 95}), Text(extent = {{-90, 80}, {90, 50}}, textString = "%name")}),
    Documentation(info = "<html><p>Integrates eleven mechanical coordinates with a prescribed or mechanically coupled rack. The default mode uses an explicit 11 by 11 linear acceleration solve. With implicitCoupling enabled, the twelve-coordinate mass balance remains visible to the Modelica compiler so connected inertias and constraints participate in the coupled solve. Wheel spin and force laws belong to the calling vehicle. Rack motion is prescribed with consistent position, velocity and acceleration inputs, and its reaction force is returned. All seventeen supplied body masses and tensors are retained, including upright inertia. The rear-frame roll coordinate preserves the FrameCompX kinematics. The caller supplies its torsional spring and damper torque.</p><p>This development core uses exact suspension geometry. It has no real-time qualification and is not yet the VehicleInterfaces chassis adapter.</p></html>"));
end Mechanism;
