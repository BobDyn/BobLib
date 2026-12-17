within BobLib.Records.VehicleRecord.ElectricDrives;

record MotorRecord

  import Modelica.Units.SI;

  parameter Modelica.Units.SI.Position mountOffset[3] = zeros(3)
    "Rigid mount position relative to the chassis attachment frame, resolved in that frame" annotation(Evaluate = false);

  parameter SI.Voltage Vdc_max = 630
    "Motor maximum DC voltage reference";
  parameter Real rpm_max_peak = 6500
    "Motor peak speed reference";
  parameter SI.Torque T_peak = 220
    "Motor peak torque";
  parameter SI.Torque T_cont = 130
    "Motor continuous torque";
  parameter SI.Current I_peak_2min = 360
    "Motor peak current";
  parameter SI.Current I_cont = 180
    "Motor continuous current";
  parameter Real Kt_Nm_per_A = 0.61
    "Motor torque constant";
  parameter SI.Time peakTime = 120
    "Peak torque/current allowance duration";
  parameter SI.Power P_mech_peak = 124e3
    "Motor peak mechanical power";
  parameter SI.Power P_cont_low = 75e3
    "Motor continuous power envelope low-speed anchor";
  parameter SI.Power P_cont_high = 75e3
    "Motor continuous power envelope high-speed anchor";
  parameter Real eta_mot(unit = "1") = 0.96
    "Motor motoring efficiency reference";
  parameter Real eta_reg(unit = "1") = 0.95
    "Motor regen efficiency reference";
  parameter SI.AngularVelocity w_eps = 1.0
    "Low-speed regularization for power-to-torque conversion";
  parameter Boolean reverseLaunch = false
    "Select reverse torque direction when starting exactly from standstill" annotation(choices(checkBox = true));
  parameter SI.Inertia rotorJ = 0.02521
    "Motor rotor inertia";
  parameter Boolean useTorqueTable = false
    "Use a torque-vs-rpm curve as an additional peak-torque cap";
  parameter Real torqueTable[:, 2] = [0.0, 1e9; 1.0, 1e9]
    "Peak torque vs speed (rpm, Nm); applied as an extra cap when useTorqueTable";

  parameter SI.Voltage V_eps(min = Modelica.Constants.small) = 1
    "Voltage regularization for the averaged constant-power load";
  parameter Real rpm_fullLoad_ref = 5300 "Full-load RPM at Vdc_max (datasheet)";
  parameter Real rpm_noLoad_ref = 6500 "No-load RPM at Vdc_max (datasheet)";
  parameter Real rpm_max_cont = 5500 "Max continuous rotation speed (datasheet) [rpm]";
  parameter Real lossTable[:, 2] = [
    0,    0;
    1000, 200;
    2000, 550;
    3000, 1050;
    4000, 1750;
    5000, 2800
  ] "Free-run loss vs speed";
  parameter Boolean enablePeakTimer = true "If true, peak limits ramp down after peakTime" annotation(choices(checkBox = true));
  parameter SI.Time tau_tau = 0.002 "Torque actuator time constant";
  annotation(
    Documentation(info = "<html>
<p>
Record <code>MotorRecord</code> contains the vehicle-level parameters passed to
<code>ElectricDrives.Motor</code>.
</p>
</html>"));
end MotorRecord;
