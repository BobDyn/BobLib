within BobLib.Chassis.Suspension.Components.FittedActuation;

function fit

  input BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.DoubleWishbone.WishboneUprightLoopRecord pGeometry;
  input BobLib.Records.VehicleRecord.Chassis.Suspension.AxleDW_BC_StabarRecord pActuation;
  input BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.Stabar.StabarRecord pStabar;
  input Real lower;
  input Real upper;
  input Integer segments;
  input Integer kind = 3 "Actuation architecture";
  output Real coefficients[segments, 2, 6];

protected
  Real vandermonde[6, 6];
  Real samples[6, 2];
  Real x;
  Real q;

algorithm
  for segment in 1:segments loop
    for i in 1:6 loop
      x := -cos(Modelica.Constants.pi*(i-1)/5);
      q := lower+(upper-lower)*(segment-0.5+0.5*x)/segments;
      samples[i, :] := geometry(pGeometry, pActuation, pStabar, q, kind);
      for j in 1:6 loop
        vandermonde[i, j] := x^(j-1);
      end for;
    end for;
    for k in 1:2 loop
      coefficients[segment, k, :] := Modelica.Math.Matrices.solve(vandermonde, samples[:, k]);
    end for;
  end for;
end fit;
