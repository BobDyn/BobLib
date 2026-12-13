within BobLib.Chassis.Suspension.Components.FittedActuation;

model Bellcrank

  extends PartialActuation(redeclare record AxleRecord = BobLib.Records.VehicleRecord.Chassis.Suspension.DoubleWishboneBellcrankRecord, final kind = 2,
    normalized(rodToLower = pAxle.actuation.rodToLower,
      rodMount = pAxle.actuation.rodMount,
      shockMount = pAxle.actuation.shockMount,
      springPoints = pAxle.actuation.springPoints,
      springTable = pAxle.actuation.springTable,
      springFreeLength = pAxle.actuation.springFreeLength,
      damperPoints = pAxle.actuation.damperPoints,
      damperTable = pAxle.actuation.damperTable,
      bellcrankPivot = pAxle.actuation.bellcrankPivot,
      bellcrankPivotAxis = pAxle.actuation.bellcrankPivotAxis,
      bellcrankRodPickup = pAxle.actuation.bellcrankRodPickup,
      bellcrankShockPickup = pAxle.actuation.bellcrankShockPickup,
      bellcrankStabarPickup = zeros(3),
      rodPickup = 1,
      shockPickup = 2,
      stabarPickup = 3));
end Bellcrank;
