within BobLib.Chassis.Interfaces;

partial model DynamicBase "Vehicle-facing chassis requirements independent of mechanical formulation"

  import Modelica.Units.SI;

  extends BobLib.Chassis.Interfaces.Base(
    final includeChassisFrame = true,
    final includeSteeringWheel = true);

  parameter Boolean includeRotorEffects = false
    "Include rotor gyroscopic and carrier-acceleration effects" annotation(Dialog(group = "Architecture"), choices(checkBox = true), Evaluate = true);

  parameter SI.Velocity initialLongitudinalVelocity = 0
    "Initial world-x velocity, also used to initialize tire spin" annotation(Dialog(group = "Initialization"));
  parameter SI.Position chassisReferencePosition[3] = {0, 0, 0}
    "Initial world position of the chassis reference frame, which sits at the sprung center of mass" annotation(Dialog(group = "Initialization"));
  parameter SI.Angle chassisReferenceAngles[3] = {0, 0, 0}
    "Initial chassis orientation from successive rotations about axes 1, 2 and 3" annotation(Dialog(group = "Initialization"));
  inner parameter Boolean headless = false
    "Run without MultiBody animation geometry"
    annotation(choices(checkBox = true), Evaluate = true, Dialog(tab = "Animation"));

  output SI.Force Fz_1 "Front-left tire normal load";
  output SI.Force Fz_2 "Front-right tire normal load";
  output SI.Force Fz_3 "Rear-left tire normal load";
  output SI.Force Fz_4 "Rear-right tire normal load";
  output SI.Angle leftSteerAngle "Front-left road wheel steer angle";
  output SI.Angle rightSteerAngle "Front-right road wheel steer angle";
  output SI.Angle avgSteerAngle "Average front road wheel steer angle";

  Modelica.Blocks.Interfaces.RealOutput vehicleSpeed(unit = "m/s")
    "Chassis speed magnitude published for controller subscribers";
  output SI.Velocity bodyVelocity[3]
    "Chassis reference-frame velocity resolved in the chassis frame";
  output SI.AngularVelocity bodyAngularVelocity[3]
    "Chassis angular velocity resolved in the chassis frame";
  output SI.Acceleration bodyAcceleration[3]
    "Chassis reference-frame acceleration resolved in the chassis frame";

  annotation(Documentation(info = "<html><p>BobLib's dynamic vehicle contract extends the adapted VehicleInterfaces two-axle connector boundary with initial reference pose, speed, rotor-effects policy and the measurements consumed by the standard EV experiments. The implementation supplies these measurements and publishes its chassis bus signals. This contract declares no bodies, axles, joints, state variables, tire laws or suspension coordinates.</p><p>Chassis implementations can use an assembled MultiBody system or a coupled independent-coordinate system. Physical calibration records and formulation-specific initialization belong to the selected implementation.</p></html>"));
end DynamicBase;
