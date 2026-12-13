within BobLib.Chassis.Internal.Lite;
record VehicleData "Seventeen bodies projected into six local coordinates"

  extends Modelica.Icons.Record;
  Real mass[17] "Sprung body followed by four bodies per corner";
  Real inertia[17, 3, 3] "Body CG inertia in reference axes";
  Real position[17, 3] "CG offsets from the sprung CG in sprung axes";
  Real rotation[17, 3, 3] "Body reference axes to sprung axes";
  Real linearJacobian[17, 3, 6] "Four lower-arm coordinates, rear frame roll, front rack displacement";
  Real angularJacobian[17, 3, 6] "Angular velocity mappings for local coordinates";
  Real velocity[17, 3] "Relative CG velocities in sprung axes";
  Real omega[17, 3] "Relative angular velocities in sprung axes";
  Real linearBias[17, 3] "Relative CG acceleration at zero local coordinate accelerations";
  Real angularBias[17, 3] "Relative angular acceleration at zero local coordinate accelerations";
  Real wheel[4, 3] "Wheel center offsets from sprung CG in sprung axes";
end VehicleData;
