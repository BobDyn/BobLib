within BobLib.Experiments.Standards;
model VehicleSimIndependent "Sim boundary with IndependentCoordinates chassis mechanics"

  extends VehicleSim(redeclare model ChassisModel = BobLib.Chassis.IndependentCoordinates);
  annotation(Documentation(info = "<html><p>Parallel Sim entry point selecting IndependentCoordinates. Plant wiring, calibration records and driver boundary are inherited from VehicleSim. The selected axles retain their assembled actuation and tire equations.</p></html>"));
end VehicleSimIndependent;
