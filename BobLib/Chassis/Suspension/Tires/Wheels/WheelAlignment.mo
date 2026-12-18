within BobLib.Chassis.Suspension.Tires.Wheels;
model WheelAlignment "Coincident wheel frames with calibration-dependent toe and camber"

  import Modelica.Mechanics.MultiBody.Frames;
  import Modelica.Units.Conversions;

  extends Modelica.Mechanics.MultiBody.Interfaces.PartialTwoFrames;
  parameter Modelica.Units.NonSI.Angle_deg staticAlpha "Toe about the inclined wheel z axis";
  parameter Modelica.Units.NonSI.Angle_deg staticGamma "Camber about the upright x axis";
  parameter Boolean inverse = false "Return to the upright axes at the mass attachment"
    annotation(Evaluate = true, choices(checkBox = true));

protected

  // A final orientation record can fold to identity for a zero-alignment export.
  // Keep the matrix in the parameter equations so overrides reach the frame.
  parameter Real alignment[3, 3] = Frames.TransformationMatrices.axesRotations(
    {1, 2, 3}, {Conversions.from_deg(staticGamma), 0, Conversions.from_deg(staticAlpha)})
    "Rotation from upright to wheel coordinates" annotation(Evaluate = false);
  parameter Real T[3, 3] = if inverse then transpose(alignment) else alignment
    "Mapping from frame a to frame b" annotation(Evaluate = false);

equation
  Connections.branch(frame_a.R, frame_b.R);
  frame_b.r_0 = frame_a.r_0;

  if Connections.rooted(frame_a.R) then
    frame_b.R = Frames.from_T(T*frame_a.R.T, T*frame_a.R.w);
    frame_a.f = -transpose(T)*frame_b.f;
    frame_a.t = -transpose(T)*frame_b.t;
  else
    frame_a.R = Frames.from_T(transpose(T)*frame_b.R.T, transpose(T)*frame_b.R.w);
    frame_b.f = -T*frame_a.f;
    frame_b.t = -T*frame_a.t;
  end if;
  annotation(Icon(graphics = {
    Line(points = {{-90, 0}, {90, 0}}, thickness = 0.5),
    Line(points = {{0, -75}, {0, 75}}, pattern = LinePattern.Dash),
    Line(points = {{-28, -72}, {28, 72}}, color = {0, 90, 130}, thickness = 1)}),
    Documentation(info = "<html><p>The wheel frame rotates about x for camber and then about z for toe. The inverse transformation returns the mass attachment to the upright axes. Both frames share the wheel center.</p></html>"));
end WheelAlignment;
