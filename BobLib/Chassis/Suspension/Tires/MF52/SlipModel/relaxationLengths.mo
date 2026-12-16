within BobLib.Chassis.Suspension.Tires.MF52.SlipModel;
function relaxationLengths "Load and camber dependent PAC2002 relaxation lengths"

  import Modelica.Units.SI;
  input BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.Tire.MF52.RelaxationRecord pSlip "Shared tire relaxation calibration";
  input SI.Force Fz "Contact normal load";
  input SI.Angle gamma "Tire inclination";
  output SI.Length sigma_kappa "Longitudinal relaxation length";
  output SI.Length sigma_alpha "Lateral relaxation length";

protected
  SI.Force Fz_eff;
  SI.Force Fz0;
  SI.Force Fz0_scaled;
  Real dfz;
  Real camber_factor;

algorithm
  assert(pSlip.V_min>0 and pSlip.sigma_kappa_default>0 and pSlip.sigma_alpha_default>0 and
    pSlip.FNOMIN>0 and pSlip.LFZO>0 and pSlip.UNLOADED_RADIUS>0,
    "TransientSlip: speed regularization, relaxation lengths, nominal load, load scale and radius must be positive");
  Fz_eff:=max(Fz, 1e-3);
  Fz0:=max(pSlip.FNOMIN, 1e-3);
  Fz0_scaled:=max(pSlip.FNOMIN*pSlip.LFZO, 1e-3);
  dfz:=(Fz_eff-Fz0_scaled)/Fz0_scaled;
  camber_factor:=1-pSlip.PKY3*abs(gamma);
  sigma_kappa:=if pSlip.PTX1>0 then
    max(1e-4, Fz_eff*(pSlip.PTX1+pSlip.PTX2*dfz)*exp(-pSlip.PTX3*dfz)*(pSlip.UNLOADED_RADIUS/Fz0)*pSlip.LSGKP)
      else pSlip.sigma_kappa_default;
  sigma_alpha:=if pSlip.PTY1>0 and pSlip.PTY2>0 then
    max(
      1e-4,
      pSlip.PTY1*sin(2*atan(Fz_eff/(pSlip.PTY2*Fz0*pSlip.LFZO)))*camber_factor*pSlip.UNLOADED_RADIUS*pSlip.LFZO*pSlip.LSGAL)
        else pSlip.sigma_alpha_default;
  annotation(Inline = true, smoothOrder = 0, Documentation(info = "<html><p>Shared relaxation calibration for the continuous slip component and numerical tire updates. The load floor, minimum lengths, fallback lengths and camber correction follow the existing TransientSlip law.</p></html>"));
end relaxationLengths;
