within BobLib.Utilities.Math;

function interpolateFixed_der "Directional derivative for a fixed linear table"

  input Real x[:] "Strictly increasing breakpoints fixed during integration";
  input Real y[size(x, 1)] "Table values fixed during integration";
  input Real xi "Evaluation abscissa";
  input Real xi_der "Abscissa derivative";
  output Real yi_der "Selected segment slope multiplied by the abscissa derivative";

protected
  Integer i;

algorithm
  assert(size(x, 1) > 0, "Interpolation requires at least one point");

  if size(x, 1) == 1 then
    yi_der := 0;
  else
    i := 1;
    while i < size(x, 1) - 1 and xi >= x[i + 1] loop
      i := i + 1;
    end while;
    assert(x[i + 1] > x[i], "Interpolation breakpoints must increase");
    yi_der := (y[i + 1] - y[i])*xi_der/(x[i + 1] - x[i]);
  end if;
  annotation(Inline = false);
end interpolateFixed_der;
