within BobLib.Chassis.Suspension.Components;

model TabularBearingTorsion "Passive tabular bearing elasticity"

  extends Modelica.Mechanics.Rotational.Interfaces.PartialCompliant;
  extends BobLib.Icons.TabularSpringIcon;
  parameter Integer points(
    min = 2,
    max = size(table, 1)) = size(table, 1) "Number of active calibrated rows" annotation(Evaluate = false);
  parameter Real table[:, 2] "Signed deflection and resisting load in radians and newton-metres" annotation(Evaluate = false);
  final parameter Real checked[size(
    table,
    1), 2] = BobLib.Utilities.Math.bearingTable(table, points) "Validated table, recomputed before initialization";

equation
  tau = BobLib.Utilities.Math.bearingLoad(phi_rel, checked, points);
  annotation(Documentation(info = "<html><p>Piecewise-linear signed load-deflection law with finite end-segment extrapolation. Positive slopes and the unloaded origin ensure passive elastic behavior. No damping or mass is added. Tangent stiffness can jump at knots; derivatives for index reduction use the active segment slope and do not assert global smoothness.</p></html>"));
end TabularBearingTorsion;
