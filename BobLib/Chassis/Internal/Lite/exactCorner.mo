within BobLib.Chassis.Internal.Lite;
function exactCorner "Evaluate one corner as a complete kinematic packet"

  import BobLib.Chassis.Internal.MinimalCoordinates.Geometry;
  input Real q "Lower-arm angle in radians";
  input Real s "Rack displacement in metres";
  input Real qd "Lower-arm angular velocity";
  input Real sd "Rack velocity";
  input BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.DoubleWishbone.WishboneUprightLoopRecord pGeometry;
  input Real rack[3] "Neutral rack pickup in design axes";
  input Real centers[4, 3] "Reference body CG positions in design axes";
  output CornerData data;

protected
  Real p[4, 3, 3];
  Real r[4, 3, 3, 3];
  Real wheel[3, 3];
  Real pq[4, 3, 3];
  Real rq[4, 3, 3, 3];
  Real ps[4, 3, 3];
  Real rs[4, 3, 3, 3];
  Real unusedWheel[3, 3];
  Real spin[3, 3];

algorithm
  (p, r, wheel) := Geometry.cornerJet({q, qd, 0}, pGeometry, rack, centers,
    {1, 0, 0}, {{0, 0, 0}, {s, sd, 0}, {0, 0, 0}});
  (pq, rq, unusedWheel) := Geometry.cornerJet({q, 1, 0}, pGeometry, rack, centers,
    {1, 0, 0}, {{0, 0, 0}, {s, 0, 0}, {0, 0, 0}});
  (ps, rs, unusedWheel) := Geometry.cornerJet({q, 0, 0}, pGeometry, rack, centers,
    {1, 0, 0}, {{0, 0, 0}, {s, 1, 0}, {0, 0, 0}});
  data.position := p[:, :, 1];
  data.rotation := r[:, :, :, 1];
  data.velocity := p[:, :, 2];
  data.linearBias := p[:, :, 3];
  data.linearJacobian[:, :, 1] := pq[:, :, 2];
  data.linearJacobian[:, :, 2] := ps[:, :, 2];
  data.wheel := wheel[:, 1];
  for i in 1:4 loop
    spin := rq[i, :, :, 2]*transpose(data.rotation[i, :, :]);
    data.angularJacobian[i, :, 1] := {spin[3, 2], spin[1, 3], spin[2, 1]};
    spin := rs[i, :, :, 2]*transpose(data.rotation[i, :, :]);
    data.angularJacobian[i, :, 2] := {spin[3, 2], spin[1, 3], spin[2, 1]};
    spin := r[i, :, :, 2]*transpose(data.rotation[i, :, :]);
    data.omega[i, :] := {spin[3, 2], spin[1, 3], spin[2, 1]};
    spin := r[i, :, :, 3]*transpose(data.rotation[i, :, :])
      +r[i, :, :, 2]*transpose(r[i, :, :, 2]);
    data.angularBias[i, :] := {spin[3, 2], spin[1, 3], spin[2, 1]};
  end for;
  annotation(Inline = false, Documentation(info = "<html><p>Three analytical directional evaluations supply the complete corner packet. The time direction supplies velocity and acceleration bias, while unit coordinate directions supply Jacobian columns. No acceleration unknown enters this evaluation. Rotations follow the exact linkage closure. A fitted implementation can supply the same packet with consistent derivatives.</p></html>"));
end exactCorner;
