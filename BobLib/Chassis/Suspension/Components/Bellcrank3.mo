within BobLib.Chassis.Suspension.Components;

model Bellcrank3

  import Modelica.Units.SI;
  import Modelica.Math.Vectors;

  extends BobLib.Icons.Bellcrank3Icon;

  // Geometry parameters
  parameter SI.Position pivot[3] "Pivot coordinates" annotation(
    Dialog(group = "Geometry"));
  parameter Modelica.Mechanics.MultiBody.Types.Axis pivotAxis "Pivot rotational axis" annotation(
    Dialog(group = "Geometry"));
  parameter SI.Position pickup_1[3] "Coordinates locating pickupFrame1 (push/pullrod pickup), in the same reference frame as pivot" annotation(
    Dialog(group = "Geometry"));
  parameter SI.Position pickup_2[3] "Coordinates locating pickupFrame2, in the same reference frame as pivot" annotation(
    Dialog(group = "Geometry"));
  parameter SI.Position pickup_3[3] "Coordinates locating pickupFrame3, in the same reference frame as pivot" annotation(
    Dialog(group = "Geometry"));

  parameter SI.Position rodMount[3] "Push/pullrod outboard pickup at rodFrame, in the same reference frame as pivot" annotation(
    Dialog(group = "Geometry"));
  parameter Modelica.Units.NonSI.Angle_deg phi_guess = 0 "Bellcrank rotation from the reference pickups whose loop branch is kept; the closer of the two solutions is chosen once at initialization" annotation(
    Dialog(group = "Initialization"));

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
  Modelica.Mechanics.MultiBody.Interfaces.Frame_a rodFrame "Push/pullrod outboard end; the rod length sets the bellcrank angle" annotation(
    Placement(
      transformation(origin = {-100, -60}, extent = {{-16, -16}, {16, 16}}),
      iconTransformation(origin = {-60, -100}, extent = {{-16, -16}, {16, 16}}, rotation = 90)));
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

  // Rod and rotational DOF. The rod length fixes the pivot angle analytically,
  // so the loop has no nonlinear solve and cannot move to its second branch.
  BobLib.Utilities.Mechanics.MultiBody.Joints.JointUSR rodLoop(
    n1_a = Vectors.normalize(pivotAxis),
    n_b = Vectors.normalize(pivotAxis),
    rRod1_ia = pickup_1 - rodMount,
    rRod2_ib = pickup_1 - pivot,
    phi_guess = phi_guess,
    sphereDiameter = jointDiameter,
    rod1Diameter = linkDiameter,
    rod2Diameter = 0,
    revoluteDiameter = jointDiameter,
    revoluteLength = jointDiameter,
    cylinderLength = jointDiameter,
    cylinderDiameter = jointDiameter,
    animation = not headless) annotation(
    Placement(transformation(origin = {-70, -40}, extent = {{10, -10}, {-10, 10}})));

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

  // The rod end must lie between the nearest and farthest points of the pickup
  // circle. Outside that band the loop has no solution. Stop with this message
  // before the MSL joint stops with a generic one.
  assert(
    (Vectors.norm(rodLoop.relativePosition.r_rel - (Vectors.normalize(pivotAxis)*rodLoop.relativePosition.r_rel)*Vectors.normalize(pivotAxis))
      - Vectors.norm((pickup_1 - pivot) - (Vectors.normalize(pivotAxis)*(pickup_1 - pivot))*Vectors.normalize(pivotAxis)))^2
      + (Vectors.normalize(pivotAxis)*(rodLoop.relativePosition.r_rel - (pickup_1 - pivot)))^2 < Vectors.norm(pickup_1 - rodMount)^2 and
    (Vectors.norm(rodLoop.relativePosition.r_rel - (Vectors.normalize(pivotAxis)*rodLoop.relativePosition.r_rel)*Vectors.normalize(pivotAxis))
      + Vectors.norm((pickup_1 - pivot) - (Vectors.normalize(pivotAxis)*(pickup_1 - pivot))*Vectors.normalize(pivotAxis)))^2
      + (Vectors.normalize(pivotAxis)*(rodLoop.relativePosition.r_rel - (pickup_1 - pivot)))^2 > Vectors.norm(pickup_1 - rodMount)^2,
    "The push/pullrod can no longer reach the bellcrank: the wishbone has moved past the travel where the rod length closes the loop. Check rodMount, pickup_1, pivot and pivotAxis against the wishbone travel. The run stops here instead of switching the bellcrank to its other assembly.");
  connect(mountFrame, rodLoop.frame_b) annotation(
    Line(points = {{-100, 0}, {-90, 0}, {-90, -40}, {-80, -40}}));
  connect(rodFrame, rodLoop.frame_a) annotation(
    Line(points = {{-100, -60}, {-54, -60}, {-54, -40}, {-60, -40}}));
  connect(rodLoop.frame_ib, toFirstPickup.frame_a) annotation(
    Line(points = {{-78, -30}, {-78, 0}, {-50, 0}}, color = {95, 95, 95}));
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
      Line(origin = {-60, -90}, points = {{0, 10}, {0, -10}}),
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
<p>
The push/pullrod is part of the model: it runs from <code>rodFrame</code> (the wishbone pickup) to the first pickup. The rod length sets the pivot angle in closed form, as in the MSL <code>JointUSR</code>. The loop has two solutions. The one closest to <code>phi_guess</code> is chosen once at initialization and kept for the whole run, so a failed solver step cannot move the bellcrank onto the other solution. If the rod cannot reach the bellcrank, the simulation stops with an assertion that names the push/pullrod. In an exported FMU the step then returns <code>fmi2Error</code>: there is no solver retry and no switch to the other branch.
</p>
</html>"));
end Bellcrank3;
