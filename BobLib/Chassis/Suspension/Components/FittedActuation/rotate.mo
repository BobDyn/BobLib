within BobLib.Chassis.Suspension.Components.FittedActuation;

function rotate

  input Real n[3];
  input Real phi;
  input Real r[3];
  output Real v[3];

algorithm
  v := cos(phi)*r + sin(phi)*cross(n, r) + (1-cos(phi))*n*(n*r);
  annotation(Inline = true);
end rotate;
