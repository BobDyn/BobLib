within BobLib.Chassis.Internal.Lite;
model MechanicalPorts "Compact mechanics with bidirectional body, suspension and rack ports"

  import Modelica.Mechanics.MultiBody.Frames;
  import BobLib.Chassis.Internal.MinimalCoordinates.Geometry;

  extends Mechanism(final implicitCoupling = true, gravity = world.gravityAcceleration(position));
  outer Modelica.Mechanics.MultiBody.World world;
  Modelica.Mechanics.MultiBody.Interfaces.Frame_b body[17]
    "Body CG frames in body reference axes, including all original body inertia"
    annotation(Placement(transformation(origin = {100, 0}, extent = {{-16, -16}, {16, 16}})));
  Modelica.Mechanics.Rotational.Interfaces.Flange_b suspension[5]
    "Relative suspension and torsion coordinates with conjugate torques"
    annotation(Placement(transformation(origin = {0, -100}, extent = {{-10, -10}, {10, 10}})));
  Modelica.Mechanics.Translational.Interfaces.Flange_b rack
    "Front rack displacement relative to its sprung housing and conjugate force"
    annotation(Placement(transformation(origin = {-100, 0}, extent = {{-10, -10}, {10, 10}})));

protected
  parameter BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.DoubleWishbone.WishboneUprightLoopRecord geometry[4](
    upperFore_i = {diagonal({1, if mod(c, 2)==1 then 1 else -1, 1})*(if c<=2 then pChassis.frontAxle.geometry.upperFore_i else pChassis.rearAxle.geometry.upperFore_i) for c in 1:4},
    upperAft_i = {diagonal({1, if mod(c, 2)==1 then 1 else -1, 1})*(if c<=2 then pChassis.frontAxle.geometry.upperAft_i else pChassis.rearAxle.geometry.upperAft_i) for c in 1:4},
    lowerFore_i = {diagonal({1, if mod(c, 2)==1 then 1 else -1, 1})*(if c<=2 then pChassis.frontAxle.geometry.lowerFore_i else pChassis.rearAxle.geometry.lowerFore_i) for c in 1:4},
    lowerAft_i = {diagonal({1, if mod(c, 2)==1 then 1 else -1, 1})*(if c<=2 then pChassis.frontAxle.geometry.lowerAft_i else pChassis.rearAxle.geometry.lowerAft_i) for c in 1:4},
    upper_o = {diagonal({1, if mod(c, 2)==1 then 1 else -1, 1})*(if c<=2 then pChassis.frontAxle.geometry.upper_o else pChassis.rearAxle.geometry.upper_o) for c in 1:4},
    lower_o = {diagonal({1, if mod(c, 2)==1 then 1 else -1, 1})*(if c<=2 then pChassis.frontAxle.geometry.lower_o else pChassis.rearAxle.geometry.lower_o) for c in 1:4},
    tie_o = {diagonal({1, if mod(c, 2)==1 then 1 else -1, 1})*(if c<=2 then pChassis.frontAxle.geometry.tie_o else pChassis.rearAxle.geometry.tie_o) for c in 1:4},
    wheelCenter = {diagonal({1, if mod(c, 2)==1 then 1 else -1, 1})*(if c<=2 then pChassis.frontAxle.geometry.wheelCenter else pChassis.rearAxle.geometry.wheelCenter) for c in 1:4}) "Mirrored hardpoints for each corner";
  parameter BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.AxleMassRecord masses[2] =
    {pChassis.frontAxle.masses, pChassis.rearAxle.masses} "Per-side mass calibration";
  parameter Real reflection[4, 3, 3] = {diagonal({1, if mod(c, 2)==1 then 1 else -1, 1}) for c in 1:4} "Corner reflection matrices";
  parameter Real centers[4, 4, 3] = {{reflection[c, :, :]*masses[if c<=2 then 1 else 2].lcaMass.rCM,
    reflection[c, :, :]*masses[if c<=2 then 1 else 2].ucaMass.rCM,
    reflection[c, :, :]*masses[if c<=2 then 1 else 2].unsprungMass.rCM,
    reflection[c, :, :]*masses[if c<=2 then 1 else 2].tieMass.rCM} for c in 1:4} "Body CG positions in mirrored design axes";
  Geometry.Context context[4] = {Geometry.Context(geometry[c],

    reflection[c, :, :]*(if c<=2 then pChassis.frontAxle.steering.leftPickup else pChassis.rearAxle.steering.leftPickup), centers[c, :, :], {1, 0, 0}) for c in 1:4};
  Real cornerPose[4, 4, 12];
  Real transform[4, 3, 3];
  Real mid[3];
  Real relativePosition[17, 3];
  Real relativeRotation[17, 3, 3];
  Real worldToBody[17, 3, 3];
  Frames.Orientation relativeOrientation[17];

equation
  mid = (pChassis.frame.frontReference+pChassis.frame.rearReference)/2;
  relativePosition[1, :] = zeros(3);
  relativeRotation[1, :, :] = identity(3);
  for c in 1:4 loop
    transform[c, :, :] = if c<=2 then identity(3) else
      [1, 0, 0;0, cos(q[5]), -sin(q[5]);0, sin(q[5]), cos(q[5])];
    for b in 1:4 loop
      for j in 1:12 loop
        cornerPose[c, b, j] = Geometry.poseComponent(q[c], if c<=2 then rackPosition else 0, context[c], b, j);
      end for;
      relativePosition[4*c-3+b, :] = mid-pChassis.frame.mass.rCM+transform[c, :, :]*(cornerPose[c, b, 1:3]-mid);
      relativeRotation[4*c-3+b, :, :] = transform[c, :, :]*
        {cornerPose[c, b, 4:6], cornerPose[c, b, 7:9], cornerPose[c, b, 10:12]};
    end for;
  end for;
  rackPosition = rack.s;
  rackVelocity = der(rackPosition);
  rackAcceleration = der(rackVelocity);
  rack.f = rackForce;
  for i in 1:5 loop
    suspension[i].phi = q[i];
    generalizedForce[i] = suspension[i].tau;
  end for;
  for i in 1:17 loop
    Connections.root(body[i].R);
    body[i].r_0 = position+Frames.resolve1(orientation, relativePosition[i, :]);
    worldToBody[i, :, :] = transpose(relativeRotation[i, :, :])*orientation.T;
    relativeOrientation[i] = Frames.from_T2(
      transpose(relativeRotation[i, :, :]),
      transpose(der(relativeRotation[i, :, :])));
    body[i].R = Frames.from_T(
      worldToBody[i, :, :],
      transpose(relativeRotation[i, :, :])*omega+relativeOrientation[i].w);
    force[i, :] = relativeRotation[i, :, :]*body[i].f;
    moment[i, :] = relativeRotation[i, :, :]*body[i].t;
  end for;
  annotation(Documentation(info = "<html><p>Mechanical ports expose the existing compact body inertia exactly once. Forces and torques entering a body CG frame are projected into the coupled equations. Attached inertias and constraints remain part of the surrounding Modelica equation system. The rack and suspension flanges are relative coordinates whose equal-and-opposite housing reactions are included by virtual work. External pinion support torque belongs to the steering transmission and its chassis mount.</p></html>"));
end MechanicalPorts;
