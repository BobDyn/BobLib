within BobLibTest.Chassis.Suspension;

model TestDoubleWishboneBellcrankStabar

  parameter Modelica.Units.SI.Position worldOffset[3] = zeros(3)
    "Translation of all fixture supports in world coordinates; preserves relative axle geometry";
  extends BobLibTest.Chassis.Suspension.TestFrAxleDW(
    frAxleDW(leftDroplink(checkTotalPower = true), rightDroplink(checkTotalPower = true)),
    axleFixed(r = {pVehicle.chassis.frontAxle.geometry.wheelCenter[1], 0,
      pVehicle.chassis.frontAxle.geometry.wheelCenter[3]} + worldOffset),
    leftJounceRef(r = leftCPInit + worldOffset),
    rightJounceRef(r = rightCPInit + worldOffset));
equation
  assert(abs(Modelica.Math.Vectors.norm(frAxleDW.leftDroplink.rRod_0) -
    frAxleDW.leftDroplink.rodLength) < 1e-8,
    "Left droplink retains its rigid length constraint during jounce and steer");
  assert(abs(Modelica.Math.Vectors.norm(frAxleDW.rightDroplink.rRod_0) -
    frAxleDW.rightDroplink.rodLength) < 1e-8,
    "Right droplink retains its rigid length constraint during jounce and steer");
  assert(abs(frAxleDW.leftDroplink.totalPower) < 1e-6,
    "Massless left droplink must conserve power");
  assert(abs(frAxleDW.rightDroplink.totalPower) < 1e-6,
    "Massless right droplink must conserve power");
  annotation(Documentation(info = "<html><p>Coverage fixture for <code>BobLib.Chassis.Suspension.DoubleWishboneBellcrankStabar</code>.</p></html>"));
end TestDoubleWishboneBellcrankStabar;
