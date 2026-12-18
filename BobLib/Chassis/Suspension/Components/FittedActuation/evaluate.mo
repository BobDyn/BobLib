within BobLib.Chassis.Suspension.Components.FittedActuation;

function evaluate

  input Real coefficients[:, :, 6];
  input Real lower;
  input Real upper;
  input Real q;
  input Integer quantity;
  input Integer derivativeOrder = 0;
  output Real value;

protected
  Integer segment;
  Real x;
  Real scale;
  Real slope;

algorithm
  assert(q>=lower and q<=upper, "Suspension coordinate outside fitted actuation envelope");
  scale := 2*size(coefficients, 1)/(upper-lower);
  segment := min(size(coefficients, 1), max(1, integer((q-lower)*scale/2)+1));
  x := (q-lower)*scale-2*segment+1;
  value := coefficients[segment, quantity, 6];
  slope := 0;
  for j in 5:-1:1 loop
    slope := slope*x+value;
    value := value*x+coefficients[segment, quantity, j];
  end for;

  if derivativeOrder==1 then
    value := slope*scale;
  end if;
end evaluate;
