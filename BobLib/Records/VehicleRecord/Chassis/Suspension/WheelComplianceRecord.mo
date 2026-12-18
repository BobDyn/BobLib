within BobLib.Records.VehicleRecord.Chassis.Suspension;
record WheelComplianceRecord "Wheel-stack elastic and damping calibration"

  import Modelica.Units.SI;
  parameter SI.TranslationalSpringConstant translationStiffness[3] = fill(
    1e7,
    3) "Local aligned-wheel x, y, z translational stiffness; illustrative defaults, replace with measured rates";
  parameter SI.RotationalSpringConstant rotationStiffness[3] = fill(
    1e5,
    3) "Successive local x, y, z rotational stiffness; intended for small wheel-stack deflections";
  parameter Real dampingRatio(min = 0) = 0.7 "Modal damping ratio used to derive parallel dampers";
  parameter SI.Mass referenceMass(min = Modelica.Constants.small) = 10 "Effective mass used only to derive damping; does not add physical wheel mass";
  parameter SI.Inertia referenceInertia[3] = fill(
    0.1,
    3) "Effective inertias used only to derive rotational damping; do not add physical inertia";
  parameter Integer translationXPoints(
    min = 2,
    max = 64) = 3 "Active translation X bearing curve rows" annotation(Evaluate = false);
  parameter Real translationXTable[64, 2] = cat(
    1,
    [-0.001, -0.001*translationStiffness[1]; 0, 0; 0.001, 0.001*translationStiffness[1]],
    zeros(61, 2)) "Local X signed deflection/load curve (m, N); unused rows ignored" annotation(Evaluate = false);
  parameter Integer translationYPoints(
    min = 2,
    max = 64) = 3 "Active translation Y bearing curve rows" annotation(Evaluate = false);
  parameter Real translationYTable[64, 2] = cat(
    1,
    [-0.001, -0.001*translationStiffness[2]; 0, 0; 0.001, 0.001*translationStiffness[2]],
    zeros(61, 2)) "Local Y signed deflection/load curve (m, N); unused rows ignored" annotation(Evaluate = false);
  parameter Integer translationZPoints(
    min = 2,
    max = 64) = 3 "Active translation Z bearing curve rows" annotation(Evaluate = false);
  parameter Real translationZTable[64, 2] = cat(
    1,
    [-0.001, -0.001*translationStiffness[3]; 0, 0; 0.001, 0.001*translationStiffness[3]],
    zeros(61, 2)) "Local Z signed deflection/load curve (m, N); unused rows ignored" annotation(Evaluate = false);
  parameter Integer rotationXPoints(
    min = 2,
    max = 64) = 3 "Active rotation X bearing curve rows" annotation(Evaluate = false);
  parameter Real rotationXTable[64, 2] = cat(
    1,
    [-0.01, -0.01*rotationStiffness[1]; 0, 0; 0.01, 0.01*rotationStiffness[1]],
    zeros(61, 2)) "Local X signed deflection/load curve (rad, N.m); unused rows ignored" annotation(Evaluate = false);
  parameter Integer rotationYPoints(
    min = 2,
    max = 64) = 3 "Active rotation Y bearing curve rows" annotation(Evaluate = false);
  parameter Real rotationYTable[64, 2] = cat(
    1,
    [-0.01, -0.01*rotationStiffness[2]; 0, 0; 0.01, 0.01*rotationStiffness[2]],
    zeros(61, 2)) "Local Y signed deflection/load curve (rad, N.m); unused rows ignored" annotation(Evaluate = false);
  parameter Integer rotationZPoints(
    min = 2,
    max = 64) = 3 "Active rotation Z bearing curve rows" annotation(Evaluate = false);
  parameter Real rotationZTable[64, 2] = cat(
    1,
    [-0.01, -0.01*rotationStiffness[3]; 0, 0; 0.01, 0.01*rotationStiffness[3]],
    zeros(61, 2)) "Local Z signed deflection/load curve (rad, N.m); unused rows ignored" annotation(Evaluate = false);
  final parameter SI.TranslationalDampingConstant translationDamping[3] = {2*dampingRatio*sqrt(BobLib.Utilities.Math.bearingCenterStiffness(translationXTable, translationXPoints)*referenceMass), 2*dampingRatio*sqrt(BobLib.Utilities.Math.bearingCenterStiffness(translationYTable, translationYPoints)*referenceMass), 2*dampingRatio*sqrt(BobLib.Utilities.Math.bearingCenterStiffness(translationZTable, translationZPoints)*referenceMass)} "Damping derived from neutral table slopes; rigs disable its application";
  final parameter SI.RotationalDampingConstant rotationDamping[3] = {2*dampingRatio*sqrt(BobLib.Utilities.Math.bearingCenterStiffness(rotationXTable, rotationXPoints)*referenceInertia[1]), 2*dampingRatio*sqrt(BobLib.Utilities.Math.bearingCenterStiffness(rotationYTable, rotationYPoints)*referenceInertia[2]), 2*dampingRatio*sqrt(BobLib.Utilities.Math.bearingCenterStiffness(rotationZTable, rotationZPoints)*referenceInertia[3])} "Damping derived from mean neutral table slopes, not outer stiffness";
end WheelComplianceRecord;
