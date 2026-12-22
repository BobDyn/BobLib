within BobLib.Experiments.Standards;
model VehicleFMICompact "FMI boundary with Compact chassis mechanics"

  extends VehicleFMI(redeclare model ChassisModel = BobLib.Chassis.Compact);
  annotation(Documentation(info = "<html><p>Parallel FMI entry point selecting Compact. Plant wiring, calibration records and driver boundary are inherited from VehicleFMI. The compact chassis is experimental. The car starts from its own calibration, as in VehicleFMI: at design suspension height, on tires that carry it.</p></html>"));
end VehicleFMICompact;
