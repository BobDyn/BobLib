within BobLib.Chassis;
model IndependentCoordinates "Full chassis with projected suspension bodies and independent corner coordinates"

  extends BobLib.Chassis.DoubleWishbone(
    frAxleDW(final useIndependentCoordinates = true),
    rrAxleDW(final useIndependentCoordinates = true));
  annotation(Documentation(info = "<html><p>Full chassis variant using moving-base independent-coordinate corners. Frame compliance, wheel and tire states, suspension actuation and VehicleInterfaces ports retain their existing physical ownership and calibration. The selected axle models control direct, bellcrank and stabilizer actuation. Internal actuation and tire equations remain assembled through Modelica.</p></html>"));
end IndependentCoordinates;
