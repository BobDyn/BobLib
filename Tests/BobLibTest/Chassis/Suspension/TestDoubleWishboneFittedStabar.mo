within BobLibTest.Chassis.Suspension;
model TestDoubleWishboneFittedStabar

  extends BobLib.Experiments.Standards.VehicleSimIndependent(
    headless = true,
    driver(steerStart = 20),
    chassis(
      redeclare model FrAxleModel = BobLib.Chassis.Suspension.DoubleWishboneFittedStabar,
      redeclare model RrAxleModel = BobLib.Chassis.Suspension.DoubleWishboneFittedStabar));
end TestDoubleWishboneFittedStabar;
