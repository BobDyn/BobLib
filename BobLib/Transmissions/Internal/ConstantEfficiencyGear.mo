within BobLib.Transmissions.Internal;
model ConstantEfficiencyGear "Fixed-ratio gear with constant bidirectional mesh efficiency"

  import Modelica.Units.SI;
  extends Modelica.Mechanics.Rotational.Icons.Gear;
  extends Modelica.Mechanics.Rotational.Interfaces.PartialElementaryTwoFlangesAndSupport2;
  extends Modelica.Thermal.HeatTransfer.Interfaces.PartialElementaryConditionalHeatPortWithoutT;

  parameter Real ratio = 1 "Input speed divided by output speed relative to the housing";
  parameter Real efficiency(min = Modelica.Constants.small, max = 1) = 1
    "Mesh efficiency in either power-flow direction" annotation(Evaluate = false);

  SI.Angle phi_a "Input angle relative to the housing";
  SI.Angle phi_b "Output angle relative to the housing";
  SI.AngularVelocity w_a "Input angular velocity relative to the housing";
  SI.AngularAcceleration a_a "Input angular acceleration relative to the housing";
  SI.Torque tauLoss "Mesh loss torque referred to the input shaft";
  SI.Torque tauLossMax "Positive-speed loss torque and upper static bound";
  SI.Torque tauLossMin "Negative-speed loss torque and lower static bound";
  Real sa(final unit = "1") "Path parameter joining acceleration and static loss torque";
  Boolean ideal "Efficiency is unity within the MSL ideal-gear tolerance";
  Boolean startForward(start = false) "Positive rotation starts from the stuck mode";
  Boolean startBackward(start = false) "Negative rotation starts from the stuck mode";
  Boolean locked(start = false) "The relative input rotation is stuck";
  Integer mode(min = -1, max = 2, start = 2, fixed = true)
    "Friction mode: backward -1, stuck 0, forward 1, ideal 2";

protected
  constant SI.AngularAcceleration unitAngularAcceleration = 1 "Acceleration scale for the path parameter";
  constant SI.Torque unitTorque = 1 "Torque scale for the path parameter";

equation
  assert(abs(ratio) > 0, "Gear ratio must be nonzero");
  assert(efficiency > 0 and efficiency <= 1, "Gear efficiency must be in (0, 1]");
  ideal = abs(efficiency-1) <= Modelica.Constants.eps;
  phi_a = flange_a.phi-phi_support;
  phi_b = flange_b.phi-phi_support;
  phi_a = ratio*phi_b;
  w_a = der(phi_a);
  a_a = der(w_a);
  0 = flange_b.tau+ratio*(flange_a.tau-tauLoss);

  tauLossMax = if noEvent(flange_a.tau >= 0) then
    (1-efficiency)*flange_a.tau else(1-1/efficiency)*flange_a.tau;
  tauLossMin = if noEvent(flange_a.tau >= 0) then
    (1-1/efficiency)*flange_a.tau else(1-efficiency)*flange_a.tau;
  startForward = pre(mode) == 0 and sa > tauLossMax/unitTorque or initial() and w_a > 0;
  startBackward = pre(mode) == 0 and sa < tauLossMin/unitTorque or initial() and w_a < 0;
  locked = not (ideal or pre(mode) == 1 or startForward or pre(mode) == -1 or startBackward);
  tauLoss = if ideal then 0 else if locked then sa*unitTorque else
    if startForward or pre(mode) == 1 then tauLossMax else tauLossMin;
  a_a = unitAngularAcceleration*(if locked then 0 else sa-tauLoss/unitTorque);
  mode = if ideal then 2 else if (pre(mode) == 1 or startForward) and w_a > 0 then 1 else
    if (pre(mode) == -1 or startBackward) and w_a < 0 then -1 else 0;
  lossPower = tauLoss*w_a;

  annotation(Documentation(info = "<html>
<p>Constant mesh efficiency with zero bearing friction, preserving the housing-relative
kinematics and stuck/rolling equations of Modelica.Mechanics.Rotational.Components.LossyGear.
The two torque bounds combine its four quadrants for equal forward and reverse efficiencies.
Their values are continuous at zero input torque. Torque-sign changes need no separate event.</p>
<p>Adapted from Modelica Standard Library 4.1.0 LossyGear.
Copyright (c) 1998-2025 Modelica Association and contributors.
The BSD 3-Clause terms are retained in Resources/Licenses/LICENSE_ModelicaStandardLibrary.txt.</p>
</html>"));
end ConstantEfficiencyGear;
