within BobLib.Utilities.Math;

pure function bearingLoad "Piecewise-linear bearing law and within-segment derivatives"
  input Real u "Signed SI deflection";
  input Real table[:, 2] "Validated SI deflection/load curve";
  input Integer points "Number of active rows";
  output Real load "Load or its time derivative in the active segment";

protected
  Integer i "Active segment index";
  Real slope "Positive tangent stiffness of active segment";

algorithm
  i := bearingInterval(u, table, points);
  slope := (table[i + 1, 2] - table[i, 2])/(table[i + 1, 1] - table[i, 1]);
  load := table[i, 2] + slope*(u - table[i, 1]);
  annotation(Inline = false, derivative(noDerivative = table) = bearingLoad_der);
end bearingLoad;
