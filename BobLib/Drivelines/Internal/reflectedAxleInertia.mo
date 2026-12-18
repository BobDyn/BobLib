within BobLib.Drivelines.Internal;
function reflectedAxleInertia "Project rigid driveline inertias into two wheel coordinates"

  import Modelica.Units.SI;
  input BobLib.Records.VehicleRecord.Drivelines.RearFinalDriveDifferentialRecord pDriveline "Final-drive ratio and carrier and halfshaft inertias";
  input SI.Inertia wheelInertia[2] "Left and right wheel inertias about their spin axes";
  input SI.Inertia inputSideInertia "Combined upstream inertia referred to the final-drive input shaft";
  output SI.Inertia M[2, 2] "Coupled wheel-coordinate inertia matrix";

protected
  SI.Inertia carrierInertia;

algorithm
  assert(
    min(wheelInertia) > 0 and inputSideInertia >= 0 and pDriveline.inputInertia >= 0 and pDriveline.halfshaft.inertia >= 0 and pDriveline.inputRatio > 0,
    "Invalid rigid driveline inertia calibration");
  carrierInertia := pDriveline.inputInertia + pDriveline.inputRatio^2*inputSideInertia;
  M := fill(carrierInertia/4, 2, 2);
  for i in 1:2 loop
    M[i, i] := M[i, i] + wheelInertia[i] + pDriveline.halfshaft.inertia;
  end for;
  annotation(Documentation(info = "<html><p>Carrier speed is the mean wheel speed. Upstream inertia therefore contributes diagonal and cross-wheel terms. All shaft speeds are relative to a common stationary carrier reference. Moving-carrier and gyroscopic corrections belong to the spatial assembly.</p></html>"));
end reflectedAxleInertia;
