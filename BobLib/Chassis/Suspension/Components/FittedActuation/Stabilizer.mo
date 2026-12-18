within BobLib.Chassis.Suspension.Components.FittedActuation;

model Stabilizer

  extends PartialActuation(redeclare record AxleRecord = BobLib.Records.VehicleRecord.Chassis.Suspension.DoubleWishboneBellcrankStabarRecord, final kind = 3,
    normalized = pAxle.actuation);
end Stabilizer;
