within BobLib.Chassis.Internal.Lite;
function cornerTerms "Assemble corner inertia and applied loads in eight coordinates"

  input CornerData data;
  input BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.AxleMassRecord pMasses;
  input Real origin[3] "Base origin in design axes";
  input Real baseOmega[3] "Base angular velocity in base axes";
  input Real gravity[3] "Gravity acceleration in base axes";
  input Real force[4, 3] = zeros(4, 3) "External forces at body CGs in base axes";
  input Real moment[4, 3] = zeros(4, 3) "External moments at body CGs in base axes";
  output Real massMatrix[8, 8] "Base translation, base rotation, arm angle and rack displacement inertia";
  output Real bias[8] "Inertial bias minus applied forces";

protected
  Real mass[4];
  Real inertia[4, 3, 3];
  Real offset[4, 3];
  Real omega[4, 3];
  Real linearBias[4, 3];
  Real angularBias[4, 3];
  Real totalForce[4, 3];

algorithm
  mass := {pMasses.lcaMass.m, pMasses.ucaMass.m, pMasses.unsprungMass.m, pMasses.tieMass.m};
  inertia := {pMasses.lcaMass.inertia, pMasses.ucaMass.inertia,
    pMasses.unsprungMass.inertia, pMasses.tieMass.inertia};
  for i in 1:4 loop
    offset[i, :] := data.position[i, :]-origin;
    omega[i, :] := baseOmega+data.omega[i, :];
    linearBias[i, :] := cross(baseOmega, cross(baseOmega, offset[i, :]))
      +2*cross(baseOmega, data.velocity[i, :])+data.linearBias[i, :];
    angularBias[i, :] := cross(baseOmega, data.omega[i, :])+data.angularBias[i, :];
    totalForce[i, :] := force[i, :]+mass[i]*gravity;
  end for;
  (massMatrix, bias) := BobLib.Utilities.Mechanics.Functions.assembleMovingBodies(
    mass, inertia, data.rotation, offset, data.linearJacobian, data.angularJacobian,
    omega, linearBias, angularBias, totalForce, moment);
  annotation(Inline = false, Documentation(info = "<html><p>All four supplied body masses are owned by this calculation, including the upright. External wheel-spin inertia remains separate. The generalized load is massMatrix*a + bias with absolute base acceleration resolved in base axes, base angular acceleration, lower-arm acceleration and rack acceleration.</p></html>"));
end cornerTerms;
