within BobLib.Utilities.Math;

function interpolateFixed "Linear interpolation of initialization-fixed table vectors"

  input Real x[:] "Strictly increasing breakpoints fixed during integration";
  input Real y[size(x, 1)] "Table values fixed during integration";
  input Real xi "Evaluation abscissa";
  output Real yi "Interpolated value with endpoint linear extrapolation";

protected
  Integer i;

algorithm
  assert(size(x, 1) > 0, "Interpolation requires at least one point");

  if size(x, 1) == 1 then
    yi := y[1];
  else
    i := 1;
    while i < size(x, 1) - 1 and xi >= x[i + 1] loop
      i := i + 1;
    end while;
    assert(x[i + 1] > x[i], "Interpolation breakpoints must increase");
    yi := y[i] + (y[i + 1] - y[i])*(xi - x[i])/(x[i + 1] - x[i]);
  end if;
  annotation(Inline = false, derivative(noDerivative = x, noDerivative = y) = interpolateFixed_der,
    Documentation(info = "<html><p>Single-output linear interpolation for tables fixed at initialization. Values and extrapolation follow Modelica.Math.Vectors.interpolate with the default search origin. The derivative follows the selected segment, including the right segment at an interior knot. Breakpoint and ordinate derivatives are excluded by the fixed-table contract.</p></html>"));
end interpolateFixed;
