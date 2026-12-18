within BobLib.Chassis.Suspension.Components.FittedActuation;

function closure

  input Real pivot[3];
  input Real axis[3];
  input Real pickup[3];
  input Real target[3];
  input Real length;
  output Real phi;

protected
  Real n[3];
  Real r[3];
  Real v[3];
  Real d[3];
  Real a;
  Real b;
  Real c;
  Real angle;
  Real plus;
  Real minus;

algorithm
  n := axis/sqrt(axis*axis);
  r := pickup-pivot;
  v := r-n*(n*r);
  d := pivot+n*(n*r)-target;
  a := 2*d*v;
  b := 2*d*cross(n, v);
  c := length^2-d*d-v*v;
  assert(a*a+b*b>1e-20 and abs(c)<sqrt(a*a+b*b),
    "Actuation mapping reached a singular or infeasible linkage configuration");
  angle := acos(c/sqrt(a*a+b*b));
  plus := atan2(sin(atan2(b, a)+angle), cos(atan2(b, a)+angle));
  minus := atan2(sin(atan2(b, a)-angle), cos(atan2(b, a)-angle));
  phi := if abs(plus)<abs(minus) then plus else minus;
end closure;
