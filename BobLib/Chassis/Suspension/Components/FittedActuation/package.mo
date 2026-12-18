within BobLib.Chassis.Suspension.Components;
package FittedActuation "Massless suspension linkage fits with bounded coordinate domains"

  extends Modelica.Icons.VariantsPackage;
  annotation(Icon(graphics = {Rectangle(extent = {{-100, 100}, {100, -100}}, lineColor = {0, 0, 0}, fillPattern = FillPattern.None)}),
    Documentation(info = "<html><p>Alternative actuation components using piecewise quintic geometry and the existing spring, damper and stabilizer calibration. Direct, bellcrank and stabilizer variants share rotational coordinate ports. Fits assert outside their declared domain. No extrapolation or real-time qualification is implied.</p></html>"));
end FittedActuation;
