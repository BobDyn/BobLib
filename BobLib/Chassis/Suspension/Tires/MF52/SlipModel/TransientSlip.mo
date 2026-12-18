within BobLib.Chassis.Suspension.Tires.MF52.SlipModel;

model TransientSlip

  import Modelica.Units.SI;

  parameter BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.Tire.MF52.RelaxationRecord pSlip "Tire relaxation and low-speed slip calibration" annotation(Dialog(group = "Calibration"));

  parameter Boolean useLowSpeedRelaxation = false
    "Shorten the transient tire response near standstill for driving simulation"
    annotation(Evaluate = true, choices(checkBox = true));

  extends BaseSlipModel;

  SI.Length u(nominal = 0.1)
    "Longitudinal deformation state";

  SI.Length v(nominal = 0.1)
    "Lateral deformation state";

  SI.Length sigma_kappa
    "PAC2002 longitudinal relaxation length";

  SI.Length sigma_alpha
    "PAC2002 lateral relaxation length";

protected
  constant SI.Velocity transitionSpeed = 2 "Contact speed above which the original relaxation law applies";
  constant Real maximumRateRatio = 81 "Ratio of accelerated to nominal relaxation rates at rest";
  Real rateRatio "Transient rate relative to the calibrated relaxation rate";
  SI.Velocity Vsx;
  SI.Velocity Vsy;
  SI.Velocity Vx_abs_eff;

  Real kappa_raw;
  Modelica.Units.SI.Angle alpha_raw;

initial equation
  u = -sigma_kappa * (Vx - R0*omega) / Vx_abs_eff;
  v = sigma_alpha * (-Vy) / Vx_abs_eff;

equation
  (sigma_kappa, sigma_alpha) = relaxationLengths(pSlip, Fz, gamma);

  // Slip velocities
  Vsx = Vx - R0 * omega;
  Vsy = -Vy;

  // Smooth regularized speed
  Vx_abs_eff = sqrt(Vx^2 + pSlip.V_min^2);

  // Both components of contact velocity matter when sliding sideways.
  // Scaling the entire balance preserves the steady solution and initial conditions.
  rateRatio = if useLowSpeedRelaxation then 1 + (maximumRateRatio - 1)*
    noEvent(max(0, 1 - (Vx^2 + Vy^2)/transitionSpeed^2))^2 else 1;
  der(u) = rateRatio * (-Vsx - (Vx_abs_eff / sigma_kappa) * u);
  der(v) = rateRatio * (Vsy - (Vx_abs_eff / sigma_alpha) * v);

  // Output slips
  kappa_raw = u / sigma_kappa;
  alpha_raw = atan2(v, sigma_alpha);

  kappa = noEvent(max(min(kappa_raw, pSlip.kappa_max), -pSlip.kappa_max));
  alpha = noEvent(max(min(alpha_raw, pSlip.alpha_max), -pSlip.alpha_max));

  annotation(
    Documentation(info = "<html>
<p>
Model <code>TransientSlip</code> computes tire slip with relaxation dynamics.
</p>
<p>
It introduces transient longitudinal and lateral slip states so users can study tire relaxation behavior at the cost of additional dynamics.
</p>
<p>The optional driving approximation shortens the response of both deformation states
below 2 m/s of planar contact speed. The gain and its slope return continuously to
the nominal law at the transition. With 0.5 m relaxation lengths and a 0.5 m/s
regularization speed, the time constant at rest changes from 1 s to about 12 ms.
This changes transient forces during launch, creep and stopping. The rate ratio
is an engineering choice for the driving simulator and has no measured tire data fit.</p>
</html>"));
end TransientSlip;
