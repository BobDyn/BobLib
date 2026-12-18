within BobLib.Utilities.Math;

pure function bearingLoad_der2 "Piecewise-linear bearing law and within-segment derivatives"
  input Real u "Signed SI deflection";
  input Real table[:, 2] "Validated SI deflection/load curve";
  input Integer points "Number of active rows";
  input Real der_u "Deflection velocity";
  input Real der2_u "Deflection acceleration within the active linear segment";
  output Real load "Load or its time derivative in the active segment";

protected
  Integer i "Active segment index";
  Real slope "Positive tangent stiffness of active segment";

algorithm
  i := bearingInterval(u, table, points);
  slope := (table[i + 1, 2] - table[i, 2])/(table[i + 1, 1] - table[i, 1]);
  load := slope*der2_u;
  annotation(Inline = false);
end bearingLoad_der2;
