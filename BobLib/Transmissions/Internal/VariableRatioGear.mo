within BobLib.Transmissions.Internal;
model VariableRatioGear

  "Two-shaft gear with a continuous ratio and housing reaction"
  import SI = Modelica.Units.SI;

  Modelica.Mechanics.Rotational.Interfaces.Flange_a inputFlange
    "Input shaft" annotation(
      Placement(transformation(extent = {{-110, -10}, {-90, 10}})));
  Modelica.Mechanics.Rotational.Interfaces.Flange_b outputFlange
    "Output shaft" annotation(
      Placement(transformation(extent = {{90, -10}, {110, 10}})));
  Modelica.Blocks.Interfaces.RealInput ratio

    "Selected gear ratio (input speed divided by output speed)" annotation(
      Placement(transformation(origin = {0, 110}, extent = {{-20, -20}, {20, 20}}, rotation = -90)));

  parameter Boolean useSupport = false "Expose housing reaction" annotation(Evaluate = true);
  parameter Real efficiency(min = Modelica.Constants.small, max = 1) = 1 "Mesh efficiency";

  Modelica.Mechanics.Rotational.Interfaces.Support support(phi = housingAngle) if useSupport annotation(
    Placement(transformation(extent = {{-10, -110}, {10, -90}})));
  SI.Angle housingAngle;
  SI.AngularVelocity w_in "Housing-relative input speed";
  SI.AngularVelocity w_out "Housing-relative output speed";
  SI.Power lossPower "Dissipation at the gear mesh";

equation
  if useSupport then
    support.tau = -inputFlange.tau - outputFlange.tau;
  else
    housingAngle = 0;
  end if;
  assert(ratio > 0 and efficiency > 0 and efficiency <= 1, "Invalid reduction or efficiency");
  w_in = der(inputFlange.phi - housingAngle);
  w_out = der(outputFlange.phi - housingAngle);
  w_in = ratio*w_out;
  outputFlange.tau = -ratio*inputFlange.tau*
    (if noEvent(w_out*outputFlange.tau <= 0) then efficiency else 1 / efficiency);
  lossPower = inputFlange.tau*w_in + outputFlange.tau*w_out;
  annotation(Documentation(info = "<html><p>The continuous reduction acts on relative shaft speeds. Torque includes the reaction at the mount and the mesh loss in either power direction.</p></html>"));
end VariableRatioGear;
