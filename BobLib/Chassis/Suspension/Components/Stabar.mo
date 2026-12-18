within BobLib.Chassis.Suspension.Components;

model Stabar "Stabar with rigid arms and compliant torsion bar"

  import Modelica.Units.SI;
  import BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.Stabar.StabarRecord;
  import Modelica.Math.Vectors;
  import BobLib.Utilities.Math.Vector.mirrorXZ;

  extends BobLib.Icons.StabarIcon;

  // Record parameters
  parameter StabarRecord pStabar "Anti-roll-bar pickup positions and torsional rate" annotation(Dialog(group = "Calibration"));
  parameter SI.Position leftDroplinkEnd[3] "Left drop-link pickup on the bellcrank at leftDroplinkFrame, in the same frame as pStabar; the right side is mirrored" annotation(Dialog(group = "Calibration"));

  // Visual parameters
  parameter SI.Length jointDiameter "Diameter of joints in the MultiBody animation; does not set joint geometry" annotation(
    Evaluate = true,
    Dialog(tab = "Animation"));
  parameter SI.Length linkDiameter "Diameter of links in the MultiBody animation; does not set structural stiffness" annotation(
    Evaluate = true,
    Dialog(tab = "Animation"));
  final parameter SI.Position barCenter[3] = {pStabar.leftBarEnd[1], 0, pStabar.leftBarEnd[3]} "Bar axis point on the vehicle centerline at supportFrame";
  outer parameter Boolean headless "Disable MultiBody animation geometry for simulation without visualization";

  // Frames
  Modelica.Mechanics.MultiBody.Interfaces.Frame_a leftDroplinkFrame "Left drop-link end on the bellcrank" annotation(
    Placement(
      transformation(origin = {-100, 0}, extent = {{-16, -16}, {16, 16}}),
      iconTransformation(origin = {-100, 20}, extent = {{-16, -16}, {16, 16}})));
  Modelica.Mechanics.MultiBody.Interfaces.Frame_a rightDroplinkFrame "Right drop-link end on the bellcrank" annotation(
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
    r = mirrorXZ(pStabar.leftArmEnd - pStabar.leftBarEnd),
    width = linkDiameter,
    height = linkDiameter,
    animation = not headless) annotation(
    Placement(transformation(origin = {70, 30}, extent = {{-10, -10}, {10, 10}}, rotation = -90)));

  // Each drop-link length fixes one bar angle analytically, so the loops have
  // no nonlinear solve and cannot move to their second branch. The right
  // drop link sets the rotation of the whole bar in its mounts, the left one
  // the twist of the left half against the right half.
  Modelica.Mechanics.MultiBody.Joints.Assemblies.JointSSR mountLoop(
    rod1Length = Vectors.norm(leftDroplinkEnd - pStabar.leftArmEnd),
    n_b = {0, 1, 0},
    rRod2_ib = mirrorXZ(pStabar.leftArmEnd) - barCenter,
    showMass = false,
    sphereDiameter = jointDiameter,
    rod1Diameter = linkDiameter,
    rod2Diameter = 0,
    revoluteDiameter = jointDiameter,
    revoluteLength = jointDiameter,
    animation = not headless) annotation(
    Placement(transformation(origin = {40, -60}, extent = {{10, -10}, {-10, 10}})));

  Modelica.Mechanics.MultiBody.Joints.Assemblies.JointSSR twistLoop(
    rod1Length = Vectors.norm(leftDroplinkEnd - pStabar.leftArmEnd),
    n_b = {0, 1, 0},
    rRod2_ib = pStabar.leftArmEnd - barCenter,
    showMass = false,
    sphereDiameter = jointDiameter,
    rod1Diameter = linkDiameter,
    rod2Diameter = 0,
    revoluteDiameter = jointDiameter,
    revoluteLength = jointDiameter,
    animation = not headless) annotation(
    Placement(transformation(origin = {-30, 0}, extent = {{-10, -10}, {10, 10}})));

  replaceable Modelica.Mechanics.Rotational.Components.Spring spring(c = pStabar.barRate) constrainedby Modelica.Mechanics.Rotational.Interfaces.PartialCompliant annotation(choicesAllMatching = true,
    Placement(transformation(origin = {-10, 40}, extent = {{-10, -10}, {10, 10}})));

  Modelica.Mechanics.MultiBody.Parts.FixedTranslation toLeftBarEnd(
    r = pStabar.leftBarEnd - barCenter,
    width = linkDiameter,
    height = linkDiameter,
    animation = not headless) annotation(
    Placement(transformation(origin = {-50, 30}, extent = {{-10, -10}, {10, 10}}, rotation = 90)));

  Modelica.Mechanics.MultiBody.Parts.FixedTranslation toRightBarEnd(
    r = mirrorXZ(pStabar.leftBarEnd) - barCenter,
    width = linkDiameter,
    height = linkDiameter,
    animation = not headless) annotation(
    Placement(transformation(origin = {50, 30}, extent = {{-10, -10}, {10, 10}}, rotation = 90)));

equation
  connect(supportFrame, mountLoop.frame_b) annotation(
    Line(points = {{0, -100}, {0, -60}, {30, -60}}));
  connect(rightDroplinkFrame, mountLoop.frame_a) annotation(
    Line(points = {{100, 0}, {90, 0}, {90, -60}, {50, -60}}));
  connect(twistLoop.frame_b, mountLoop.frame_ib) annotation(
    Line(points = {{-20, 0}, {32, 0}, {32, -50}}, color = {95, 95, 95}));
  connect(leftDroplinkFrame, twistLoop.frame_a) annotation(
    Line(points = {{-100, 0}, {-40, 0}}));
  connect(twistLoop.frame_ib, toLeftBarEnd.frame_a) annotation(
    Line(points = {{-22, 10}, {-22, 16}, {-50, 16}, {-50, 20}}, color = {95, 95, 95}));
  connect(toLeftBarEnd.frame_b, toLeftArmEnd.frame_a) annotation(
    Line(points = {{-50, 40}, {-50, 60}, {-70, 60}, {-70, 40}}, color = {95, 95, 95}));
  connect(toRightBarEnd.frame_a, mountLoop.frame_ib) annotation(
    Line(points = {{50, 20}, {50, 0}, {32, 0}, {32, -50}}, color = {95, 95, 95}));
  connect(toRightBarEnd.frame_b, toRightArmEnd.frame_a) annotation(
    Line(points = {{50, 40}, {50, 60}, {70, 60}, {70, 40}}, color = {95, 95, 95}));
  connect(twistLoop.axis, spring.flange_a) annotation(
    Line(points = {{-20, 8}, {-18, 8}, {-18, 24}, {-26, 24}, {-26, 40}, {-20, 40}}));
  connect(twistLoop.bearing, spring.flange_b) annotation(
    Line(points = {{-20, 4}, {6, 4}, {6, 40}, {0, 40}}));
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
<p>
The drop links are part of the model: each runs from its bellcrank pickup (<code>leftDroplinkFrame</code>, <code>rightDroplinkFrame</code>) to its arm end. Each drop-link length sets one bar angle in closed form, as in the MSL <code>JointSSR</code>. The right link sets the rotation of the bar in its mounts, and the left link sets the twist of the left half. Each loop has two solutions. The one closest to the reference geometry is chosen once at initialization and kept for the whole run, so a failed solver step cannot move the bar onto the other solution. If a drop link can no longer reach its arm, the simulation stops with an assertion; in an exported FMU the step returns <code>fmi2Error</code>.
</p>
</html>"));
end Stabar;