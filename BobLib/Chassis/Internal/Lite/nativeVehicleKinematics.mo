within BobLib.Chassis.Internal.Lite;
pure function nativeVehicleKinematics "Bulk exact geometry evaluation using fixed stack storage"
  input Real cg[3];
  input Real mid[3];
  input Real sourceMass[9];
  input Real sourceInertia[9, 3, 3];
  input Real geometry[2, 8, 3];
  input Real centers[2, 4, 3];
  input Real rack[2, 3];
  input Real q[6];
  input Real qd[6];
  output Real mass[17];
  output Real inertia[17, 3, 3];
  output Real position[17, 3];
  output Real rotation[17, 3, 3];
  output Real linearJacobian[17, 3, 6];
  output Real angularJacobian[17, 3, 6];
  output Real velocity[17, 3];
  output Real omega[17, 3];
  output Real linearBias[17, 3];
  output Real angularBias[17, 3];
  output Real wheel[4, 3];

  external "C" BobLib_liteVehicleKinematics(cg, mid, sourceMass, sourceInertia,
    geometry, centers, rack, q, qd, mass, inertia, position, rotation,
    linearJacobian, angularJacobian, velocity, omega, linearBias, angularBias, wheel)
    annotation(Include = "#include \"BobLibLiteKinematics.h\"", IncludeDirectory = "modelica://BobLib/Resources/Include");
end nativeVehicleKinematics;
