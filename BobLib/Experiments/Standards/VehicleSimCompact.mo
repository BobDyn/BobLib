within BobLib.Experiments.Standards;
model VehicleSimCompact "Sim boundary with Compact chassis mechanics"

  extends VehicleSim(redeclare model ChassisModel = BobLib.Chassis.Compact);
  annotation(Documentation(info = "<html><p>Parallel Sim entry point selecting Compact. Plant wiring, calibration records and driver boundary are inherited from VehicleSim. The compact chassis is experimental. The FMI starting pose is the preserved prototype pose and must be recomputed for other calibrations.</p></html>"));
end VehicleSimCompact;
