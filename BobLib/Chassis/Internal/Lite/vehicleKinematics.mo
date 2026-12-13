within BobLib.Chassis.Internal.Lite;
function vehicleKinematics "Exact full-vehicle geometry for the compact dynamics core"

  input BobLib.Records.VehicleRecord.Chassis.FrameRecord pFrame;
  input BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.DoubleWishbone.WishboneUprightLoopRecord pGeometry[2];
  input BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.AxleMassRecord pMasses[2];
  input Real rackPickup[2, 3] "Front and rear neutral left rack pickups";
  input Real q[6] "Four arm angles, rear frame roll relative to front, front rack displacement";
  input Real qd[6] "Local coordinate rates";
  output VehicleData data;

protected
  Real geometry[2, 8, 3];
  Real centers[2, 4, 3];
  Real masses[9];
  Real tensors[9, 3, 3];

algorithm
  masses[1] := pFrame.mass.m;
  tensors[1, :, :] := pFrame.mass.inertia;
  for a in 1:2 loop
    geometry[a, :, :] := {pGeometry[a].lowerFore_i, pGeometry[a].lowerAft_i,
      pGeometry[a].upperFore_i, pGeometry[a].upperAft_i, pGeometry[a].lower_o,
      pGeometry[a].upper_o, pGeometry[a].tie_o, pGeometry[a].wheelCenter};
    centers[a, :, :] := {pMasses[a].lcaMass.rCM, pMasses[a].ucaMass.rCM,
      pMasses[a].unsprungMass.rCM, pMasses[a].tieMass.rCM};
    masses[4*a-2:4*a+1] := {pMasses[a].lcaMass.m, pMasses[a].ucaMass.m,
      pMasses[a].unsprungMass.m, pMasses[a].tieMass.m};
    tensors[4*a-2:4*a+1, :, :] := {pMasses[a].lcaMass.inertia, pMasses[a].ucaMass.inertia,
      pMasses[a].unsprungMass.inertia, pMasses[a].tieMass.inertia};
  end for;
  (data.mass, data.inertia, data.position, data.rotation, data.linearJacobian,
    data.angularJacobian, data.velocity, data.omega, data.linearBias,
    data.angularBias, data.wheel) := nativeVehicleKinematics(pFrame.mass.rCM,
      (pFrame.frontReference+pFrame.rearReference)/2, masses, tensors, geometry,
      centers, rackPickup, q, qd);
  annotation(Inline = false, Documentation(info = "<html><p>Exact analytical geometry evaluated in one native call with fixed-size stack scratch. The Modelica reference implementation is vehicleKinematicsModelica. The native path changes storage and evaluation overhead while retaining the same kinematic equations and coordinate conventions.</p></html>"));
end vehicleKinematics;
