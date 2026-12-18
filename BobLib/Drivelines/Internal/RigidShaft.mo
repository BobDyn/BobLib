within BobLib.Drivelines.Internal;
model RigidShaft "Rigid torsional connection with algebraic reaction torque"

  extends Modelica.Mechanics.Rotational.Interfaces.PartialCompliant;

equation
  phi_rel = 0;
  annotation(Icon(graphics = {
    Rectangle(extent = {{-100, 10}, {100, -10}}, lineColor = {64, 64, 64}, fillColor = {160, 160, 160}, fillPattern = FillPattern.Solid),
    Text(extent = {{-150, 70}, {150, 40}}, textString = "%name", lineColor = {0, 0, 255})}),
    Documentation(info = "<html><p>Both flange angles coincide. The surrounding mechanical assembly determines transmitted torque and retains its rotor inertias and support reactions. This connection has no torsional compliance or independent state.</p></html>"));
end RigidShaft;
