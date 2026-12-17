within BobLib.Chassis.Internal.Lite;
record CornerData "Geometry and derivatives in the suspension mount axes"

  extends Modelica.Icons.Record;
  Real position[4, 3] "Lower arm, upper arm, upright and tie CG positions in design axes";
  Real rotation[4, 3, 3] "Body reference axes to mount axes";
  Real linearJacobian[4, 3, 2] "CG derivatives with respect to lower-arm angle and rack displacement";
  Real angularJacobian[4, 3, 2] "Angular velocity per lower-arm speed and rack speed in mount axes";
  Real velocity[4, 3] "Relative CG velocity in mount axes";
  Real omega[4, 3] "Relative angular velocity in mount axes";
  Real linearBias[4, 3] "Relative CG acceleration at zero coordinate acceleration";
  Real angularBias[4, 3] "Relative angular acceleration at zero coordinate acceleration";
  Real wheel[3] "Wheel center in design axes";
end CornerData;
