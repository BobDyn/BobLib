within BobLib.Chassis.Internal.Lite;
function vehicleTerms "Assemble full-vehicle mass matrix and bias in twelve coordinates"

  input VehicleData data;
  input Real baseOmega[3] "Sprung angular velocity in sprung axes";
  input Real gravity[3] "Gravity acceleration in sprung axes";
  input Real force[17, 3] = zeros(17, 3) "Applied CG forces in sprung axes";
  input Real moment[17, 3] = zeros(17, 3) "Applied CG moments in sprung axes";
  output Real massMatrix[12, 12];
  output Real bias[12];

algorithm
  (massMatrix, bias) := BobLib.Utilities.Mechanics.Functions.assembleRelativeBodies(
    data.mass, data.inertia, data.rotation, data.position, data.linearJacobian,
    data.angularJacobian, data.velocity, data.omega, data.linearBias, data.angularBias,
    baseOmega, gravity, force, moment);
  annotation(Inline = false);
end vehicleTerms;
