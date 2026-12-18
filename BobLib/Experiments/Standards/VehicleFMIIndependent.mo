within BobLib.Experiments.Standards;
model VehicleFMIIndependent "FMI boundary with IndependentCoordinates chassis mechanics"

  extends VehicleFMI(redeclare model ChassisModel = BobLib.Chassis.IndependentCoordinates);
  annotation(Documentation(info = "<html><p>Parallel FMI entry point selecting IndependentCoordinates. Plant wiring, calibration records and driver boundary are inherited from VehicleFMI. The selected axles retain their assembled actuation and tire equations.</p></html>"));
end VehicleFMIIndependent;
