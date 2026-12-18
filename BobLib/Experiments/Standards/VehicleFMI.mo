within BobLib.Experiments.Standards;

model VehicleFMI

  "Driver-input-only BobLib vehicle entrypoint for FMI, DIL, and early SIL coupling"

  replaceable model ChassisModel = BobLib.Chassis.DoubleWishbone constrainedby BobLib.Chassis.Interfaces.DynamicBase
    "Chassis formulation sharing the external driver boundary" annotation(choicesAllMatching = true);

  extends BaseClasses.PartialVehicleFMI(
    redeclare replaceable ChassisModel chassis(
      redeclare record ChassisRecord = VehicleRecord.ChassisRecord,
      pChassis = pVehicle.chassis));
  extends BobLib.Icons.SimulationIcon;

  annotation(
    experiment(StartTime = 0.0, StopTime = 10, Tolerance = 1e-06, Interval = 0.002),
    __OpenModelica_commandLineOptions = "--matchingAlgorithm=PFPlusExt --indexReductionMethod=dynamicStateSelection -d=initialization,NLSanalyticJacobian,disableStartCalc --maxSizeLinearTearing=5000 --generateDynamicJacobian=none",
    __OpenModelica_simulationFlags(
      jacobian = "internalNumerical",
      lv = "LOG_STDOUT,LOG_ASSERT,LOG_STATS",
      noEquidistantTimeGrid = "()",
      noEventEmit = "()",
      s = "dassl",
      variableFilter = "time|.*Command|vehicleSpeed|accX|accY|handwheelAngle|steerExcess|handwheelTorque|Fz_.*|leftSteerAngle|rightSteerAngle|roll|sideslip|velX|velY|yawVel|vcu\\..*|brakes\\..*"),
    Documentation(info = "<html>
<p>
Model <code>VehicleFMI</code> is the Standards entry point for a
driver-input-only full vehicle. It is intended for FMI export,
driver-in-the-loop, hardware-driver coupling, and earlier software-in-the-loop
workflows where an external source owns the driver commands.
</p>
<p>
The public signal boundary is limited to driver-environment commands:
steering-wheel angle, accelerator pedal, and brake pedal. The configured BobLib
VCU and EV plant remain inside the model, EV ready-to-drive/direct-torque
defaults are internal, and subsystems exchange information through the internal
VehicleInterfaces control bus.
</p>
</html>"));
end VehicleFMI;
