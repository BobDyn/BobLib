within BobLib.Drivelines.Internal;
function differentialCapacity "Static differential transfer capacity from shared calibration"

  import BobLib.Drivelines.Types.DifferentialArchitecture;
  input BobLib.Records.VehicleRecord.Drivelines.DifferentialRecord pDifferential "Preload, drive and coast calibration";
  input DifferentialArchitecture architecture "Differential torque-sharing architecture";
  input Modelica.Units.SI.Torque carrierTorque "Signed torque at the differential carrier";
  output Modelica.Units.SI.Torque capacity "Maximum static transfer torque between outputs";
  output Real slidingRatio "Sliding capacity divided by static capacity";

protected
  Real fraction;
  Real ratio;

algorithm
  assert(abs(abs(pDifferential.driveSideTorqueSign) - 1) < 1e-12 and pDifferential.preloadTorque >= 0 and
    pDifferential.driveLockingFraction >= 0 and pDifferential.driveLockingFraction <= 1 and
    pDifferential.coastLockingFraction >= 0 and pDifferential.coastLockingFraction <= 1 and
    pDifferential.driveTorqueBiasRatio >= 1 and pDifferential.coastTorqueBiasRatio >= 1 and
    pDifferential.slidingFrictionRatio > 0 and pDifferential.slidingFrictionRatio <= 1, "Invalid differential calibration");
  fraction := if pDifferential.driveSideTorqueSign*carrierTorque >= 0 then pDifferential.driveLockingFraction
    else pDifferential.coastLockingFraction;
  ratio := if pDifferential.driveSideTorqueSign*carrierTorque >= 0 then pDifferential.driveTorqueBiasRatio
    else pDifferential.coastTorqueBiasRatio;
  capacity := if architecture == DifferentialArchitecture.ClutchLSD then pDifferential.preloadTorque + fraction*abs(carrierTorque)/2
    elseif architecture == DifferentialArchitecture.TorqueBiasing then (ratio - 1)/(ratio + 1)*abs(carrierTorque)/2
    else 0;
  slidingRatio := if architecture == DifferentialArchitecture.ClutchLSD then pDifferential.slidingFrictionRatio else 1;
  annotation(Documentation(info = "<html><p>Uses the same torque-sign drive/coast convention as Differential1D. The locked architecture uses a separate kinematic constraint. A torque-biasing differential has zero capacity at zero input torque under this calibration law.</p></html>"));
end differentialCapacity;
