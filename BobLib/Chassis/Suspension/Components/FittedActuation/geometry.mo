within BobLib.Chassis.Suspension.Components.FittedActuation;

function geometry

  input BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.DoubleWishbone.WishboneUprightLoopRecord pGeometry;
  input BobLib.Records.VehicleRecord.Chassis.Suspension.AxleDW_BC_StabarRecord pActuation;
  input BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.Stabar.StabarRecord pStabar;
  input Real q;
  input Integer kind = 3 "Direct, bellcrank, or bellcrank with stabilizer";
  output Real y[2] "Spring length and physical left bar-arm angle";

protected
  Real n[3];
  Real nb[3];
  Real pivot[3];
  Real rod[3];
  Real shock[3];
  Real pickup[3];
  Real theta;
  Real lowerBall[3];
  Real upperPivot[3];
  Real upperAxis[3];
  Real upperAngle;

algorithm
  pivot := (pGeometry.lowerFore_i+pGeometry.lowerAft_i)/2;
  n := pGeometry.lowerFore_i-pGeometry.lowerAft_i;
  n := n/sqrt(n*n);

  if pActuation.rodToLower then
    rod := pivot+rotate(n, q, pActuation.rodMount-pivot);
  else
    lowerBall := pivot+rotate(n, q, pGeometry.lower_o-pivot);
    upperPivot := (pGeometry.upperFore_i+pGeometry.upperAft_i)/2;
    upperAxis := pGeometry.upperFore_i-pGeometry.upperAft_i;
    upperAxis := upperAxis/sqrt(upperAxis*upperAxis);
    upperAngle := closure(upperPivot, upperAxis, pGeometry.upper_o, lowerBall,
      Modelica.Math.Vectors.length(pGeometry.upper_o-pGeometry.lower_o));
    rod := upperPivot+rotate(upperAxis, upperAngle, pActuation.rodMount-upperPivot);
  end if;

  if kind==1 then
    y[1] := Modelica.Math.Vectors.length(rod-pActuation.shockMount);
    y[2] := 0;
  else
  nb := pActuation.bellcrankPivotAxis;
  nb := nb/sqrt(nb*nb);
  theta := closure(pActuation.bellcrankPivot, nb, pActuation.bellcrankRodPickup,
    rod, Modelica.Math.Vectors.length(pActuation.bellcrankRodPickup-pActuation.rodMount));
  shock := pActuation.bellcrankPivot+rotate(nb, theta,
    pActuation.bellcrankShockPickup-pActuation.bellcrankPivot);
  pickup := pActuation.bellcrankPivot+rotate(nb, theta,
    pActuation.bellcrankStabarPickup-pActuation.bellcrankPivot);
  y[1] := Modelica.Math.Vectors.length(shock-pActuation.shockMount);
  y[2] := if kind==3 then closure(pStabar.leftBarEnd, {0, 1, 0}, pStabar.leftArmEnd,
    pickup, Modelica.Math.Vectors.length(pActuation.bellcrankStabarPickup-pStabar.leftArmEnd)) else 0;
  end if;
end geometry;
