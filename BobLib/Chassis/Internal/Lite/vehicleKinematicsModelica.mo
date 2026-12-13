within BobLib.Chassis.Internal.Lite;
function vehicleKinematicsModelica "Exact full-vehicle geometry for the compact dynamics core"

  input BobLib.Records.VehicleRecord.Chassis.FrameRecord pFrame;
  input BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.DoubleWishbone.WishboneUprightLoopRecord pGeometry[2];
  input BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.AxleMassRecord pMasses[2];
  input Real rackPickup[2, 3] "Front and rear neutral left rack pickups";
  input Real q[6] "Four arm angles, rear frame roll relative to front, front rack displacement";
  input Real qd[6] "Local coordinate rates";
  output VehicleData data;

protected
  BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.DoubleWishbone.WishboneUprightLoopRecord geometry;
  BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.AxleMassRecord masses;
  CornerData corner;
  Real mirror[3, 3];
  Real rearRotation[3, 3];
  Real transform[3, 3];
  Real rack[3];
  Real centers[4, 3];
  Real mid[3];
  Real relativePosition[3];
  Real relativeOmega[3];
  Integer body;

algorithm
  data.mass := zeros(17);
  data.inertia := zeros(17, 3, 3);
  data.position := zeros(17, 3);
  data.rotation := zeros(17, 3, 3);
  data.linearJacobian := zeros(17, 3, 6);
  data.angularJacobian := zeros(17, 3, 6);
  data.velocity := zeros(17, 3);
  data.omega := zeros(17, 3);
  data.linearBias := zeros(17, 3);
  data.angularBias := zeros(17, 3);
  data.mass[1] := pFrame.mass.m;
  data.inertia[1, :, :] := pFrame.mass.inertia;
  data.rotation[1, :, :] := identity(3);
  mid := (pFrame.frontReference+pFrame.rearReference)/2;
  rearRotation := [1, 0, 0; 0, cos(q[5]), -sin(q[5]); 0, sin(q[5]), cos(q[5])];
  for c in 1:4 loop
    geometry := pGeometry[if c<=2 then 1 else 2];
    masses := pMasses[if c<=2 then 1 else 2];
    rack := rackPickup[if c<=2 then 1 else 2, :];
    mirror := diagonal({1, if mod(c, 2)==1 then 1 else -1, 1});
    geometry.lowerFore_i := mirror*geometry.lowerFore_i;
    geometry.lowerAft_i := mirror*geometry.lowerAft_i;
    geometry.upperFore_i := mirror*geometry.upperFore_i;
    geometry.upperAft_i := mirror*geometry.upperAft_i;
    geometry.lower_o := mirror*geometry.lower_o;
    geometry.upper_o := mirror*geometry.upper_o;
    geometry.tie_o := mirror*geometry.tie_o;
    geometry.wheelCenter := mirror*geometry.wheelCenter;
    rack := mirror*rack;
    centers := {mirror*masses.lcaMass.rCM, mirror*masses.ucaMass.rCM,
      mirror*masses.unsprungMass.rCM, mirror*masses.tieMass.rCM};
    corner := exactCorner(q[c], if c<=2 then q[6] else 0, qd[c],
      if c<=2 then qd[6] else 0, geometry, rack, centers);
    transform := if c<=2 then identity(3) else rearRotation;
    relativeOmega := if c<=2 then zeros(3) else {qd[5], 0, 0};
    data.wheel[c, :] := if c<=2 then corner.wheel-pFrame.mass.rCM
      else mid-pFrame.mass.rCM+transform*(corner.wheel-mid);
    data.mass[4*c-2:4*c+1] := {masses.lcaMass.m, masses.ucaMass.m,
      masses.unsprungMass.m, masses.tieMass.m};
    data.inertia[4*c-2:4*c+1, :, :] := {
      mirror*masses.lcaMass.inertia*mirror, mirror*masses.ucaMass.inertia*mirror,
      mirror*masses.unsprungMass.inertia*mirror, mirror*masses.tieMass.inertia*mirror};
    for i in 1:4 loop
      body := 4*c-3+i;
      relativePosition := transform*(corner.position[i, :]-mid);
      data.position[body, :] := mid-pFrame.mass.rCM+relativePosition;
      data.rotation[body, :, :] := transform*corner.rotation[i, :, :];
      data.linearJacobian[body, :, c] := transform*corner.linearJacobian[i, :, 1];
      data.angularJacobian[body, :, c] := transform*corner.angularJacobian[i, :, 1];

      if c<=2 then
        data.linearJacobian[body, :, 6] := corner.linearJacobian[i, :, 2];
        data.angularJacobian[body, :, 6] := corner.angularJacobian[i, :, 2];
      else
        data.linearJacobian[body, :, 5] := cross({1, 0, 0}, relativePosition);
        data.angularJacobian[body, :, 5] := {1, 0, 0};
      end if;
      data.velocity[body, :] := transform*corner.velocity[i, :]+cross(relativeOmega, relativePosition);
      data.omega[body, :] := relativeOmega+transform*corner.omega[i, :];
      data.linearBias[body, :] := transform*corner.linearBias[i, :]
        +2*cross(relativeOmega, transform*corner.velocity[i, :])
        +cross(relativeOmega, cross(relativeOmega, relativePosition));
      data.angularBias[body, :] := transform*corner.angularBias[i, :]
        +cross(relativeOmega, transform*corner.omega[i, :]);
    end for;
  end for;
  annotation(Inline = false, Documentation(info = "<html><p>The sprung body is attached to the front section, matching FrameCompX. Rear roll is measured from that section about the midpoint of the axle references. Each axle contributes both wishbones, upright and tie rod on each side. Rack housing and wheel-spin inertia are supplied by their owning subsystems.</p></html>"));
end vehicleKinematicsModelica;
