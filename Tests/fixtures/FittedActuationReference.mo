within;
package FittedActuationReference "Original massless MultiBody mechanisms used to check the fitted prototype"

  // Frozen assembled reference from BobLib f35fa2f, before closed-form linkage replacement.
  model AssembledBellcrank

    import Modelica.Units.SI;
    import Modelica.Math.Vectors;

    extends BobLib.Icons.Bellcrank3Icon;

    // Geometry parameters
    parameter SI.Position pivot[3] "Pivot coordinates" annotation(
      Dialog(group = "Geometry"));
    parameter Modelica.Mechanics.MultiBody.Types.Axis pivotAxis "Pivot rotational axis" annotation(
      Dialog(group = "Geometry"));
    parameter SI.Position pickup_1[3] "Coordinates locating pickupFrame1, in the same reference frame as pivot" annotation(
      Dialog(group = "Geometry"));
    parameter SI.Position pickup_2[3] "Coordinates locating pickupFrame2, in the same reference frame as pivot" annotation(
      Dialog(group = "Geometry"));
    parameter SI.Position pickup_3[3] "Coordinates locating pickupFrame3, in the same reference frame as pivot" annotation(
      Dialog(group = "Geometry"));

    // Visual parameters
    parameter SI.Position visualPickups[3, 3] = {pickup_1, pickup_2, pickup_3}
      "Pickup coordinates in outline order, independent of connector numbering" annotation(Dialog(group = "Animation"));
    parameter SI.Length linkDiameter "Diameter of links in the MultiBody animation; does not set structural stiffness" annotation(
      Dialog(tab = "Animation", group = "Sizing"));
    parameter SI.Length jointDiameter "Diameter of joints in the MultiBody animation; does not set joint geometry" annotation(
      Dialog(tab = "Animation", group = "Sizing"));
    outer parameter Boolean headless "Disable MultiBody animation geometry for simulation without visualization";

    // Frames
    Modelica.Mechanics.MultiBody.Interfaces.Frame_a mountFrame annotation(
      Placement(
        transformation(origin = {-100, 0}, extent = {{-16, -16}, {16, 16}}),
        iconTransformation(origin = {-100, 0}, extent = {{-16, -16}, {16, 16}}, rotation = 0)));
    Modelica.Mechanics.MultiBody.Interfaces.Frame_b pickupFrame1 annotation(
      Placement(
        transformation(origin = {0, -100}, extent = {{-16, -16}, {16, 16}}, rotation = -90),
        iconTransformation(origin = {0, -100}, extent = {{-16, -16}, {16, 16}}, rotation = 90)));
    Modelica.Mechanics.MultiBody.Interfaces.Frame_b pickupFrame2 annotation(
      Placement(
        transformation(origin = {100, 0}, extent = {{-16, -16}, {16, 16}}),
        iconTransformation(origin = {100, 0}, extent = {{-16, -16}, {16, 16}})));
    Modelica.Mechanics.MultiBody.Interfaces.Frame_b pickupFrame3 annotation(
      Placement(
        transformation(origin = {0, 100}, extent = {{-16, -16}, {16, 16}}, rotation = 90),
        iconTransformation(origin = {0, 100}, extent = {{-16, -16}, {16, 16}}, rotation = 90)));

    // Rotational DOF
    Modelica.Mechanics.MultiBody.Joints.Revolute revolute(
      n = Vectors.normalize(pivotAxis),
      animation = not headless,
      cylinderLength = jointDiameter,
      cylinderDiameter = jointDiameter,
      stateSelect = StateSelect.prefer,
      phi(nominal = 0.05),
      w(start = 0, nominal = 1)) annotation(
      Placement(transformation(origin = {-65, 0}, extent = {{-10, -10}, {10, 10}})));

    // Visualization
    Modelica.Mechanics.MultiBody.Visualizers.FixedShape side_1(
      lengthDirection = Vectors.normalize(visualPickups[1, :] - pivot),
      length = Vectors.norm(visualPickups[1, :] - pivot),
      width = linkDiameter*0.75,
      height = linkDiameter*0.75,
      widthDirection = Vectors.normalize(pivotAxis),
      shapeType = "cylinder",
      animation = not headless) annotation(
      Placement(transformation(origin = {-30, -20}, extent = {{-10, -10}, {10, 10}})));

    Modelica.Mechanics.MultiBody.Visualizers.FixedShape side_2(
      r_shape = visualPickups[1, :] - pickup_1,
      lengthDirection = Vectors.normalize(visualPickups[2, :] - visualPickups[1, :]),
      widthDirection = Vectors.normalize(pivotAxis),
      length = Vectors.norm(visualPickups[2, :] - visualPickups[1, :]),
      width = linkDiameter*0.75,
      height = linkDiameter*0.75,
      shapeType = "cylinder",
      animation = not headless) annotation(
      Placement(transformation(origin = {10, -20}, extent = {{-10, -10}, {10, 10}})));

    Modelica.Mechanics.MultiBody.Visualizers.FixedShape side_3(
      r_shape = visualPickups[2, :] - pickup_2,
      lengthDirection = Vectors.normalize(visualPickups[3, :] - visualPickups[2, :]),
      length = Vectors.norm(visualPickups[3, :] - visualPickups[2, :]),
      width = linkDiameter*0.75,
      height = linkDiameter*0.75,
      widthDirection = Vectors.normalize(pivotAxis),
      shapeType = "cylinder",
      animation = not headless) annotation(
      Placement(transformation(origin = {50, -20}, extent = {{-10, -10}, {10, 10}})));

    Modelica.Mechanics.MultiBody.Visualizers.FixedShape side_4(
      r_shape = visualPickups[3, :] - pickup_3,
      lengthDirection = Vectors.normalize(pivot - visualPickups[3, :]),
      widthDirection = Vectors.normalize(pivotAxis),
      length = Vectors.norm(pivot - visualPickups[3, :]),
      width = linkDiameter*0.75,
      height = linkDiameter*0.75,
      shapeType = "cylinder",
      animation = not headless) annotation(
      Placement(transformation(origin = {40, 30}, extent = {{-10, -10}, {10, 10}}, rotation = 180)));

  protected

    // Kinematics
    Modelica.Mechanics.MultiBody.Parts.FixedTranslation toFirstPickup(
      final r = pickup_1 - pivot,
      final extra = 0.0,
      animation = false) annotation(
      Placement(transformation(origin = {-40, 0}, extent = {{-10, -10}, {10, 10}})));

    Modelica.Mechanics.MultiBody.Parts.FixedTranslation toSecondPickup(
      final r = pickup_2 - pickup_1,
      final extra = 0.0,
      animation = false) annotation(
      Placement(transformation(extent = {{-10, -10}, {10, 10}})));

    Modelica.Mechanics.MultiBody.Parts.FixedTranslation toThirdPickup(
      final r = pickup_3 - pickup_2,
      final extra = 0.0,
      animation = false) annotation(
      Placement(transformation(origin = {40, 0}, extent = {{-10, -10}, {10, 10}})));

  equation
    connect(mountFrame, revolute.frame_a) annotation(
      Line(points = {{-100, 0}, {-75, 0}}));
    connect(revolute.frame_b, toFirstPickup.frame_a) annotation(
      Line(points = {{-55, 0}, {-50, 0}}, color = {95, 95, 95}));
    connect(toFirstPickup.frame_b, toSecondPickup.frame_a) annotation(
      Line(points = {{-30, 0}, {-10, 0}}, color = {95, 95, 95}));
    connect(toSecondPickup.frame_b, toThirdPickup.frame_a) annotation(
      Line(points = {{10, 0}, {30, 0}}, color = {95, 95, 95}));
    connect(toThirdPickup.frame_b, pickupFrame3) annotation(
      Line(points = {{50, 0}, {60, 0}, {60, 60}, {0, 60}, {0, 100}}, color = {95, 95, 95}));
    connect(pickupFrame1, toFirstPickup.frame_b) annotation(
      Line(points = {{0, -100}, {0, -60}, {-20, -60}, {-20, 0}, {-30, 0}, {-30, 0}}));
    connect(toSecondPickup.frame_b, pickupFrame2) annotation(
      Line(points = {{10, 0}, {20, 0}, {20, -40}, {80, -40}, {80, 0}, {100, 0}}, color = {95, 95, 95}));
    connect(side_1.frame_a, toFirstPickup.frame_a) annotation(
      Line(points = {{-40, -20}, {-50, -20}, {-50, 0}}, color = {95, 95, 95}));
    connect(side_2.frame_a, toSecondPickup.frame_a) annotation(
      Line(points = {{0, -20}, {-10, -20}, {-10, 0}}, color = {95, 95, 95}));
    connect(side_3.frame_a, toThirdPickup.frame_a) annotation(
      Line(points = {{40, -20}, {30, -20}, {30, 0}}, color = {95, 95, 95}));
    connect(side_4.frame_a, toThirdPickup.frame_b) annotation(
      Line(points = {{50, 30}, {60, 30}, {60, 0}, {50, 0}}, color = {95, 95, 95}));
    annotation(Diagram,
      Icon(graphics = {
        Line(origin = {-90, 0}, points = {{10, 0}, {-10, 0}}),
        Line(origin = {0, -90}, points = {{0, 10}, {0, -10}}),
        Line(origin = {90, 0}, points = {{-10, 0}, {10, 0}}),
        Line(origin = {0, 90}, points = {{0, -10}, {0, 10}})
      }),
      Documentation(info = "<html>
  <p>
  Model <code>Bellcrank3</code> represents a suspension bellcrank with three driven pickups.
  </p>
  <p>
  It converts rod motion about a pivot axis into shock, bar, or additional linkage motion while preserving multibody force paths.
  </p>
  </html>"));
  end AssembledBellcrank;

  // Frozen assembled reference from BobLib f35fa2f, before closed-form linkage replacement.
  model AssembledStabilizer "Stabar with rigid arms and compliant torsion bar"

    import Modelica.Units.SI;
    import BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.Stabar.StabarRecord;
    import BobLib.Utilities.Math.Vector;

    extends BobLib.Icons.StabarIcon;

    // Record parameters
    parameter StabarRecord pStabar "Anti-roll-bar pickup positions and torsional rate" annotation(Dialog(group = "Calibration"));

    // Visual parameters
    parameter SI.Length jointDiameter "Diameter of joints in the MultiBody animation; does not set joint geometry" annotation(
      Evaluate = true,
      Dialog(tab = "Animation"));
    parameter SI.Length linkDiameter "Diameter of links in the MultiBody animation; does not set structural stiffness" annotation(
      Evaluate = true,
      Dialog(tab = "Animation"));
    outer parameter Boolean headless "Disable MultiBody animation geometry for simulation without visualization";

    // Frames
    Modelica.Mechanics.MultiBody.Interfaces.Frame_b leftArmFrame annotation(
      Placement(
        transformation(origin = {-100, 0}, extent = {{-16, -16}, {16, 16}}),
        iconTransformation(origin = {-100, 20}, extent = {{-16, -16}, {16, 16}})));
    Modelica.Mechanics.MultiBody.Interfaces.Frame_b rightArmFrame annotation(
      Placement(
        transformation(origin = {100, 0}, extent = {{-16, -16}, {16, 16}}),
        iconTransformation(origin = {100, 20}, extent = {{-16, -16}, {16, 16}})));
    Modelica.Mechanics.MultiBody.Interfaces.Frame_a supportFrame annotation(
      Placement(
        transformation(origin = {0, -100}, extent = {{-16, -16}, {16, 16}}, rotation = -90),
        iconTransformation(origin = {0, -30}, extent = {{-16, -16}, {16, 16}}, rotation = -90)));

    Modelica.Mechanics.MultiBody.Parts.FixedTranslation toLeftArmEnd(
      r = pStabar.leftArmEnd - pStabar.leftBarEnd,
      width = linkDiameter,
      height = linkDiameter,
      animation = not headless) annotation(
      Placement(transformation(origin = {-70, 30}, extent = {{10, -10}, {-10, 10}}, rotation = 90)));

    Modelica.Mechanics.MultiBody.Parts.FixedTranslation toRightArmEnd(
      r = Vector.mirrorXZ(pStabar.leftArmEnd - pStabar.leftBarEnd),
      width = linkDiameter,
      height = linkDiameter,
      animation = not headless) annotation(
      Placement(transformation(origin = {70, 30}, extent = {{-10, -10}, {10, 10}}, rotation = -90)));

    Modelica.Mechanics.MultiBody.Joints.Revolute stabarAxis(n = {0, 1, 0},
                                                            useAxisFlange = true,
                                                            animation = not headless,
                                                            cylinderLength = jointDiameter,
                                                            cylinderDiameter = jointDiameter,
                                                            phi(nominal = 0.05),
                                                            w(start = 0, nominal = 1)) annotation(
      Placement(transformation(origin = {-30, 0}, extent = {{-10, -10}, {10, 10}}, rotation = -180)));

    Modelica.Mechanics.MultiBody.Joints.Revolute mountAxis(
      n = {0, 1, 0},
      animation = false,
      phi(nominal = 0.05),
      w(start = 0, nominal = 1)) annotation(
      Placement(transformation(origin = {0, -70}, extent = {{10, -10}, {-10, 10}}, rotation = 90)));

    replaceable Modelica.Mechanics.Rotational.Components.Spring spring(c = pStabar.barRate) constrainedby Modelica.Mechanics.Rotational.Interfaces.PartialCompliant annotation(choicesAllMatching = true,
      Placement(transformation(origin = {-34, -20}, extent = {{-10, -10}, {10, 10}})));

    Modelica.Mechanics.MultiBody.Parts.FixedTranslation toLeftBarEnd(
      r = pStabar.leftBarEnd - {pStabar.leftBarEnd[1], 0, pStabar.leftBarEnd[3]},
      width = linkDiameter,
      height = linkDiameter,
      animation = not headless) annotation(
      Placement(transformation(origin = {-50, 30}, extent = {{-10, -10}, {10, 10}}, rotation = 90)));

    Modelica.Mechanics.MultiBody.Parts.FixedTranslation toRightBarEnd(
      r = Vector.mirrorXZ(pStabar.leftBarEnd) - {pStabar.leftBarEnd[1], 0, pStabar.leftBarEnd[3]},
      width = linkDiameter,
      height = linkDiameter,
      animation = not headless) annotation(
      Placement(transformation(origin = {50, 30}, extent = {{-10, -10}, {10, 10}}, rotation = 90)));

  equation
    connect(supportFrame, mountAxis.frame_b) annotation(
      Line(points = {{0, -100}, {0, -80}}));
    connect(stabarAxis.frame_a, mountAxis.frame_a) annotation(
      Line(points = {{-20, 0}, {0, 0}, {0, -60}}, color = {95, 95, 95}));
    connect(stabarAxis.frame_b, toLeftBarEnd.frame_a) annotation(
      Line(points = {{-40, 0}, {-50, 0}, {-50, 20}}, color = {95, 95, 95}));
    connect(toLeftBarEnd.frame_b, toLeftArmEnd.frame_a) annotation(
      Line(points = {{-50, 40}, {-50, 60}, {-70, 60}, {-70, 40}}, color = {95, 95, 95}));
    connect(toLeftArmEnd.frame_b, leftArmFrame) annotation(
      Line(points = {{-70, 20}, {-70, 0}, {-100, 0}}, color = {95, 95, 95}));
    connect(stabarAxis.support, spring.flange_b) annotation(
      Line(points = {{-24, -10}, {-24, -20}}));
    connect(stabarAxis.frame_a, toRightBarEnd.frame_a) annotation(
      Line(points = {{-20, 0}, {50, 0}, {50, 20}}, color = {95, 95, 95}));
    connect(toRightBarEnd.frame_b, toRightArmEnd.frame_a) annotation(
      Line(points = {{50, 40}, {50, 60}, {70, 60}, {70, 40}}, color = {95, 95, 95}));
    connect(toRightArmEnd.frame_b, rightArmFrame) annotation(
      Line(points = {{70, 20}, {70, 0}, {100, 0}}, color = {95, 95, 95}));
    connect(spring.flange_a, stabarAxis.axis) annotation(
      Line(points = {{-44, -20}, {-44, -10}, {-30, -10}}));
    annotation(experiment(StartTime = 0, StopTime = 1, Tolerance = 1e-06, Interval = 0.002),
      Diagram,
      Icon(graphics = {
        Line(origin = {-92, 20}, points = {{-8, 0}, {8, 0}}),
        Line(origin = {92, 20}, points = {{-8, 0}, {8, 0}}),
        Line(origin = {0, -31}, points = {{0, 1}, {0, 17}})
      }),
      Documentation(info = "<html>
  <p>
  Model <code>Stabar</code> represents a stabilizer-bar linkage with rigid arms and compliant torsion-bar behavior.
  </p>
  <p>
  It couples left and right suspension travel through the bar geometry and rate supplied by the axle record.
  </p>
  </html>"));
  end AssembledStabilizer;

  model Side

    import Modelica.Math.Vectors;
    parameter BobLib.Records.VehicleRecord.Chassis.Suspension.DoubleWishboneBellcrankStabarRecord p "Reference axle calibration";
    parameter Real side = 1 "Left is +1 and right is -1";
    final parameter Real S[3, 3] = diagonal({1, side, 1}) "Reflection from left reference coordinates";
    final parameter Real pivot[3] = (p.geometry.lowerFore_i+p.geometry.lowerAft_i)/2 "Lower-arm reference pivot";
    Modelica.Mechanics.MultiBody.Interfaces.Frame_a base;
    Modelica.Mechanics.MultiBody.Interfaces.Frame_b barPickup;
    Modelica.Mechanics.Rotational.Interfaces.Flange_a drive;

    Modelica.Mechanics.MultiBody.Parts.FixedTranslation toLower(r = S*pivot);

    Modelica.Mechanics.MultiBody.Joints.Revolute lower(
      n = S*Vectors.normalize(p.geometry.lowerFore_i-p.geometry.lowerAft_i),
      useAxisFlange = true);

    final parameter Real upperPivot[3] = (p.geometry.upperFore_i+p.geometry.upperAft_i)/2 "Upper-arm reference pivot";

    Modelica.Mechanics.MultiBody.Parts.FixedTranslation toUpper(r = S*upperPivot);

    Modelica.Mechanics.MultiBody.Joints.Revolute upper(n = S*Vectors.normalize(p.geometry.upperFore_i-p.geometry.upperAft_i));

    Modelica.Mechanics.MultiBody.Parts.FixedTranslation toUpperBall(r = S*(p.geometry.upper_o-upperPivot));

    Modelica.Mechanics.MultiBody.Parts.FixedTranslation toLowerBall(r = S*(p.geometry.lower_o-pivot));

    Modelica.Mechanics.MultiBody.Joints.SphericalSpherical upright(rodLength = Vectors.length(p.geometry.upper_o-p.geometry.lower_o));

    Modelica.Mechanics.MultiBody.Parts.FixedTranslation toRod(r = S*(p.actuation.rodMount-(if p.actuation.rodToLower then pivot else upperPivot)));

    Modelica.Mechanics.MultiBody.Parts.FixedTranslation toBell(r = S*p.actuation.bellcrankPivot);

    Modelica.Mechanics.MultiBody.Parts.FixedTranslation toShock(r = S*p.actuation.shockMount);

    AssembledBellcrank bell(
      pivot = S*p.actuation.bellcrankPivot, pivotAxis = S*p.actuation.bellcrankPivotAxis,
      pickup_1 = S*p.actuation.bellcrankRodPickup, pickup_2 = S*p.actuation.bellcrankShockPickup,
      pickup_3 = S*p.actuation.bellcrankStabarPickup, linkDiameter = 0.02, jointDiameter = 0.03);

    BobLib.Chassis.Suspension.Components.Rod rod(n1_a = S*Vectors.normalize(p.actuation.bellcrankPivotAxis),
      r_a = S*p.actuation.bellcrankRodPickup, r_b = S*p.actuation.rodMount, linkDiameter = 0.02, jointDiameter = 0.03);

    BobLib.Chassis.Suspension.Components.ShockLinkage shock(s_0 = p.actuation.springFreeLength,
      springTable = p.actuation.springTable, damperTable = p.actuation.damperTable);

    Modelica.Mechanics.MultiBody.Joints.SphericalSpherical drop(
      rodLength = Vectors.length(p.actuation.bellcrankStabarPickup-p.stabilizer.leftArmEnd));

  equation
    connect(base, toLower.frame_a);
    connect(base, toBell.frame_a);
    connect(base, toShock.frame_a);
    connect(toLower.frame_b, lower.frame_a);
    connect(base, toUpper.frame_a);
    connect(toUpper.frame_b, upper.frame_a);
    connect(upper.frame_b, toUpperBall.frame_a);
    connect(lower.frame_b, toLowerBall.frame_a);
    connect(toLowerBall.frame_b, upright.frame_a);
    connect(toUpperBall.frame_b, upright.frame_b);

    if p.actuation.rodToLower then
      connect(lower.frame_b, toRod.frame_a);
    else
      connect(upper.frame_b, toRod.frame_a);
    end if;
    connect(drive, lower.axis);
    connect(toRod.frame_b, rod.frame_b);
    connect(rod.frame_a, bell.pickupFrame1);
    connect(toBell.frame_b, bell.mountFrame);
    connect(bell.pickupFrame2, shock.frame_a);
    connect(toShock.frame_b, shock.frame_b);
    connect(bell.pickupFrame3, drop.frame_b);
    connect(drop.frame_a, barPickup);
  end Side;

  model Probe

    parameter Boolean rear = false "Select the rear calibration" annotation(choices(checkBox = true));
    parameter BobLib.Records.VehicleDefn.EVBatInvMotDiff_DWBCStabar_DWBCStabarRecord vehicle "Full vehicle calibration";
    final parameter BobLib.Records.VehicleRecord.Chassis.Suspension.DoubleWishboneBellcrankStabarRecord p =
      if rear then vehicle.chassis.rearAxle else vehicle.chassis.frontAxle "Selected axle calibration";
    inner Modelica.Mechanics.MultiBody.World world(enableAnimation = false);
    inner parameter Boolean headless = true "Disable reference visualizers" annotation(choices(checkBox = true));
    Side left(p = p);
    Side right(p = p, side = -1);
    BobLib.Chassis.Suspension.Components.FittedActuation.Stabilizer fitted(pAxle = p);
    AssembledStabilizer bar(pStabar = p.stabilizer, linkDiameter = 0.02, jointDiameter = 0.03);
    Modelica.Mechanics.MultiBody.Parts.FixedTranslation toBar(r = {p.stabilizer.leftBarEnd[1], 0, p.stabilizer.leftBarEnd[3]});
    Modelica.Mechanics.Rotational.Sources.Position driveLeft(exact = true);
    Modelica.Mechanics.Rotational.Sources.Position driveRight(exact = true);
    Real leftTorqueError = left.drive.tau-fitted.left.tau;
    Real rightTorqueError = right.drive.tau-fitted.right.tau;
    Real leftLengthError = left.shock.lineForceWithMass.s-fitted.leftValues[1];
    Real rightLengthError = right.shock.lineForceWithMass.s-fitted.rightValues[1];
    Real twistError = bar.spring.phi_rel+fitted.twist;
    Real referencePower = left.drive.tau*der(left.drive.phi)+right.drive.tau*der(right.drive.phi);
    Real fittedPower = fitted.left.tau*der(fitted.left.phi)+fitted.right.tau*der(fitted.right.phi);

  equation
    driveLeft.phi_ref = 0.13*sin(2*Modelica.Constants.pi*time);
    driveRight.phi_ref = -0.11*sin(2*Modelica.Constants.pi*time+0.2);
    connect(world.frame_b, left.base);
    connect(world.frame_b, right.base);
    connect(world.frame_b, toBar.frame_a);
    connect(toBar.frame_b, bar.supportFrame);
    connect(left.barPickup, bar.leftArmFrame);
    connect(right.barPickup, bar.rightArmFrame);
    connect(driveLeft.flange, left.drive);
    connect(driveRight.flange, right.drive);
    connect(driveLeft.flange, fitted.left);
    connect(driveRight.flange, fitted.right);
  end Probe;
end FittedActuationReference;
