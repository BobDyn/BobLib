within BobLib.Transmissions;
model SpeedScheduledTransmission

  "Hysteretic speed schedule with a continuous ratio transition"

  import Modelica.Units.SI;

  parameter BobLib.Records.VehicleRecord.Transmissions.FixedRatioRecord pTransmission "Transmission reduction calibration" annotation(Dialog(group = "Calibration"));

  extends VehicleInterfaces.Icons.Transmission;

  extends BobLib.Transmissions.Interfaces.Base(
    final ratioMultiplier = appliedRatio / pTransmission.gearRatio,
    includeMount = includeEngineBearing or includeDrivelineBearing or usingMultiBodyEngine or usingMultiBodyDriveline);

  parameter Modelica.Mechanics.MultiBody.Types.Axis shaftAxis = {0, 1, 0}
    "Common input/output rotation axis in transmissionMount" annotation(Dialog(group = "Operating settings"), Evaluate = true);

  parameter BobLib.Records.VehicleRecord.Transmissions.SpeedScheduledTransmissionRecord pSchedule
    "Gear ratios and shift thresholds" annotation(Dialog(group = "Calibration"));
  parameter Real axleReduction(min = Modelica.Constants.small) = 1 "Reduction downstream of this transmission";
  output Real appliedRatio(start = pTransmission.gearRatio*pSchedule.gearRatios[pSchedule.initialGear])
    "Instantaneous reduction including the fixed stage";
  output Integer selectedGear "Gear requested by the scheduler";

  BobLib.Transmissions.Internal.SpeedGearScheduler scheduler(
    nGears = pSchedule.nGears, gearRatios = pSchedule.gearRatios,
    upshiftSpeeds = pSchedule.upshiftSpeeds, downshiftSpeeds = pSchedule.downshiftSpeeds,
    initialGear = pSchedule.initialGear) annotation(
      Placement(transformation(origin = {-40, 40}, extent = {{-10, -10}, {10, 10}})));

  BobLib.Transmissions.Internal.VariableRatioGear gear(
    efficiency = pTransmission.efficiency, useSupport = includeMount) annotation(
      Placement(transformation(extent = {{-24, -24}, {24, 24}})));

  Modelica.Mechanics.Rotational.Sensors.SpeedSensor outputSpeed annotation(
      Placement(transformation(origin = {58, 48}, extent = {{10, -10}, {-10, 10}})));

  output SI.AngularVelocity w_out "Transmission output speed";

protected
  outer Modelica.Mechanics.MultiBody.World world;

  Modelica.Mechanics.MultiBody.Parts.Mounting1D housing(n = Modelica.Math.Vectors.normalizeWithAssert(shaftAxis)) if includeMount annotation(
    Placement(visible = includeMount, transformation(origin = {0, -60}, extent = {{-10, -10}, {10, 10}})));

  BobLib.Transmissions.Interfaces.TransmissionBus transmissionBus annotation(
    Placement(transformation(extent = {{-60, 50}, {-40, 70}})));

  BobLib.Transmissions.Interfaces.TransmissionControlBus transmissionControlBus
    "Typed transmissionControlBus signal contract" annotation(
      Placement(transformation(origin = {-75, 80}, extent = {{-10, -10}, {10, 10}})));

initial equation
  appliedRatio = pTransmission.gearRatio*scheduler.ratio;

equation
  assert(pSchedule.shiftTime > 0 and pSchedule.wheelRadius > 0 and axleReduction > 0, "Invalid shift calibration");
  scheduler.vehicleSpeed = noEvent(abs(gear.w_out))*pSchedule.wheelRadius / axleReduction;
  selectedGear = scheduler.gear;
  pSchedule.shiftTime*der(appliedRatio) = pTransmission.gearRatio*scheduler.ratio - appliedRatio;
  gear.ratio = appliedRatio;
  connect(transmissionControlBus, controlBus.transmissionControlBus) annotation(
    Line(points = {{-75, 80}, {-75, 60}, {-100, 60}}, color = {255, 204, 51}, thickness = 0.5));
  assert(not includeMount or world.driveTrainMechanics3D,
    "Mounted transmission requires world.driveTrainMechanics3D=true");
  connect(gear.support, housing.flange_b) annotation(
    Line(visible = includeMount, points = {{0, -24}, {20, -24}, {20, -60}, {10, -60}}, color = {0, 0, 0}));
  connect(housing.frame_a, transmissionMount) annotation(
    Line(visible = includeMount, points = {{0, -70}, {0, -100}}, color = {95, 95, 95}));
  connect(engineFlange.bearingFrame, transmissionMount) annotation(
    Line(
      visible = includeMount,
      points = {{-100, 0}, {-90, 0}, {-90, -90}, {0, -90}, {0, -100}},
      color = {95, 95, 95}));
  connect(drivelineFlange.bearingFrame, transmissionMount) annotation(
    Line(visible = includeMount, points = {{100, 0}, {90, 0}, {90, -90}, {0, -90}, {0, -100}}, color = {95, 95, 95}));
  connect(scheduler.gear, transmissionControlBus.currentGear) annotation(
    Line(points = {{-41, 90}, {-75, 90}, {-75, 80}}, color = {255, 127, 0}));
  w_out = outputSpeed.w;

  connect(controlBus.transmissionBus, transmissionBus) annotation(
    Line(points = {{-100, 60}, {-50, 60}}, color = {255, 204, 51}, thickness = 0.5));
  connect(engineFlange.flange, gear.inputFlange) annotation(
    Line(points = {{-100, 0}, {-24, 0}}, color = {135, 135, 135}, thickness = 0.5));
  connect(gear.outputFlange, drivelineFlange.flange) annotation(
    Line(points = {{24, 0}, {100, 0}}, color = {135, 135, 135}, thickness = 0.5));
  connect(outputSpeed.flange, gear.outputFlange) annotation(
    Line(points = {{68, 48}, {80, 48}, {80, 0}, {24, 0}}, color = {0, 0, 0}));
  connect(outputSpeed.w, transmissionBus.outputSpeed) annotation(
    Line(points = {{47, 48}, {45, 48}, {45, 60}, {-50, 60}}, color = {0, 0, 127}));

  annotation(Documentation(info = "<html><p>The output speed and rolling radius determine the selected gear. The ratio approaches its target with a first-order lag. This represents a continuous reduction during a shift. Clutch slip, heat and torque interruptions require a separate clutch model.</p></html>"));
end SpeedScheduledTransmission;
