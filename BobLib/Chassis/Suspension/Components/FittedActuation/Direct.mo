within BobLib.Chassis.Suspension.Components.FittedActuation;

model Direct

  extends PartialActuation(redeclare record AxleRecord = BobLib.Records.VehicleRecord.Chassis.Suspension.DoubleWishboneDirectRecord, final kind = 1,
    normalized(rodToLower = pAxle.actuation.rodToLower,
      rodMount = pAxle.actuation.rodMount,
      shockMount = pAxle.actuation.shockMount,
      springPoints = pAxle.actuation.springPoints,
      springTable = pAxle.actuation.springTable,
      springFreeLength = pAxle.actuation.springFreeLength,
      damperPoints = pAxle.actuation.damperPoints,
      damperTable = pAxle.actuation.damperTable,
      bellcrankPivot = zeros(3),
      bellcrankPivotAxis = {1, 0, 0},
      bellcrankRodPickup = zeros(3),
      bellcrankShockPickup = zeros(3),
      bellcrankStabarPickup = zeros(3),
      rodPickup = 1,
      shockPickup = 2,
      stabarPickup = 3));
end Direct;
