within BobLibTest.Chassis.Suspension;

model TestDoubleWishboneBellcrankStabar

  parameter Modelica.Units.SI.Position worldOffset[3] = zeros(3)
    "Translation of all fixture supports in world coordinates with relative axle geometry preserved";

  extends BobLibTest.Chassis.Suspension.TestFrAxleDW(
    frAxleDW(stabar(twistLoop(checkTotalPower = true), mountLoop(checkTotalPower = true))),
    axleFixed(r = {pVehicle.chassis.frontAxle.geometry.wheelCenter[1], 0,
      pVehicle.chassis.frontAxle.geometry.wheelCenter[3]} + worldOffset),
    leftJounceRef(r = leftCPInit + worldOffset),
    rightJounceRef(r = rightCPInit + worldOffset));

equation
  assert(abs(Modelica.Math.Vectors.norm(frAxleDW.stabar.twistLoop.frame_im.r_0 - frAxleDW.stabar.twistLoop.frame_a.r_0) -
    frAxleDW.stabar.twistLoop.rod1Length) < 1e-8,
    "Twist linkage retains its rigid length constraint during jounce and steer");
  assert(abs(Modelica.Math.Vectors.norm(frAxleDW.stabar.mountLoop.frame_im.r_0 - frAxleDW.stabar.mountLoop.frame_a.r_0) -
    frAxleDW.stabar.mountLoop.rod1Length) < 1e-8,
    "Mount linkage retains its rigid length constraint during jounce and steer");
  assert(abs(frAxleDW.stabar.twistLoop.totalPower) < 1e-6,
    "Massless twist linkage must conserve power");
  assert(abs(frAxleDW.stabar.mountLoop.totalPower) < 1e-6,
    "Massless mount linkage must conserve power");
  annotation(Documentation(info = "<html><p>Coverage fixture for <code>BobLib.Chassis.Suspension.DoubleWishboneBellcrankStabar</code>.</p></html>"));
end TestDoubleWishboneBellcrankStabar;
