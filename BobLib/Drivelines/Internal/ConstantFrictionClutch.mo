within BobLib.Drivelines.Internal;
model ConstantFrictionClutch "Constant friction clutch with conditioned friction coordinate"

  import Modelica.Units.SI;
  extends Modelica.Mechanics.Rotational.Icons.Clutch;
  extends Modelica.Mechanics.Rotational.Interfaces.PartialCompliantWithRelativeStates;
  SI.AngularVelocity w_relfric "Relative friction velocity";
  SI.AngularAcceleration a_relfric "Relative friction acceleration";
  SI.Torque tau0 "Sliding torque at zero speed";
  SI.Torque tau0_max "Static torque capacity";
  Boolean free "True when normal force is absent";
  Real sa(unit = "1") "Friction path parameter";
  Boolean startForward(start = false, fixed = true) "Start of positive sliding";
  Boolean startBackward(start = false, fixed = true) "Start of negative sliding";
  Boolean locked(start = false) "Static friction is active";
  constant Integer Unknown = 3, Free = 2, Forward = 1, Stuck = 0, Backward = -1;
  Integer mode(min = Backward, max = Unknown, start = Unknown, fixed = true) "Friction mode";
  constant SI.Torque unitTorque = 1;

  // Scale the friction coordinate without changing the sticking or sliding law.
  // Regression coverage spans paired inertias from 0.0002 to 2 kg.m2.
  // At the smallest inertia, 1 N.m produces 10000 rad/s2 relative acceleration.
  constant SI.AngularAcceleration unitAngularAcceleration = 10000
    "Acceleration scale of the friction coordinate; not a physical acceleration limit";
  extends Modelica.Thermal.HeatTransfer.Interfaces.PartialElementaryConditionalHeatPortWithoutT;
  parameter Real slidingFrictionRatio(min = 0) = 0.85 "Constant sliding friction coefficient";
  parameter Real peak(min = 1) = 1 "Static to sliding friction coefficient ratio";
  parameter Real cgeo(min = 0) = 1 "Friction geometry factor";
  parameter SI.Force fn_max(min = 0) = 1 "Normal-force scale for normalized input";
  parameter SI.AngularVelocity w_small = 1e10 "Velocity jump threshold when reinitializing slip";
  Modelica.Blocks.Interfaces.RealInput f_normalized "Normalized normal force"
    annotation(Placement(transformation(origin = {0, 100}, extent = {{-20, -20}, {20, 20}}, rotation = -90)));
  SI.Force fn "Normal force";
  Real mu "Signed sliding friction coefficient";

equation

  // Retain the standard event-generating torque and velocity comparisons.
  // Suppressing torque events can advance breakaway under a smooth load ramp.
  startForward = pre(mode) == Stuck and (sa > tau0_max/unitTorque or pre(startForward) and sa > tau0/unitTorque)
    or pre(mode) == Backward and w_relfric > w_small or initial() and w_relfric > 0;
  startBackward = pre(mode) == Stuck and (sa < -tau0_max/unitTorque or pre(startBackward) and sa < -tau0/unitTorque)
    or pre(mode) == Forward and w_relfric < -w_small or initial() and w_relfric < 0;
  locked = not free and not (pre(mode) == Forward or startForward or pre(mode) == Backward or startBackward);
  a_relfric/unitAngularAcceleration = if locked then 0 else if free then sa
    else if startForward then sa - tau0_max/unitTorque
    else if startBackward then sa + tau0_max/unitTorque
    else if pre(mode) == Forward then sa - tau0_max/unitTorque
    else if pre(mode) == Backward then sa + tau0_max/unitTorque
    else sa - sign(w_relfric)*tau0_max/unitTorque;
  mode = if free then Free
    else if (pre(mode)==Forward or pre(mode)==Free or startForward) and w_relfric > 0 then Forward
    else if (pre(mode)==Backward or pre(mode)==Free or startBackward) and w_relfric < 0 then Backward else Stuck;
  w_relfric = w_rel;
  a_relfric = a_rel;
  fn = fn_max*f_normalized;
  free = fn <= 0;
  tau0 = slidingFrictionRatio*cgeo*fn;
  tau0_max = peak*tau0;
  mu = if startForward then slidingFrictionRatio
    elseif startBackward then -slidingFrictionRatio
    elseif pre(mode) == Forward then slidingFrictionRatio
    else -slidingFrictionRatio;
  tau = if locked then sa*unitTorque
    elseif free then 0
    else mu*cgeo*fn;
  lossPower = tau*w_relfric;
  annotation(Documentation(info = "<html>
<p>Constant-coefficient specialization of Modelica 4.1.0
<code>Mechanics.Rotational.Components.Clutch</code> and
<code>Mechanics.Rotational.Interfaces.PartialFriction</code>.
The friction state machine is adapted from the Modelica Standard Library,
Copyright Modelica Association and contributors, under its BSD 3-Clause license.
See <code>BobLib/Resources/Licenses/LICENSE_ModelicaStandardLibrary.txt</code>.</p>
<p>Static and sliding torque limits, breakaway hysteresis, and the velocity-driven
mode transitions are retained, including event-generating torque comparisons
for accurate breakaway under a smooth load ramp. Scaling the coordinate's
acceleration branch improves conditioning without adding creep,
changing inertia, or imposing a velocity reset.</p>
<p>This helper supports constant sliding friction only. It intentionally avoids
an external one-row interpolation table, allowing analytic nonlinear Jacobians.</p>
</html>"));
end ConstantFrictionClutch;
