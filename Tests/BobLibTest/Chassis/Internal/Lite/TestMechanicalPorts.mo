within BobLibTest.Chassis.Internal.Lite;
model TestMechanicalPorts "Moving support, attached inertia and rack power balance"

  import Modelica.Mechanics.MultiBody.Frames;
  parameter Integer bodyIndex = 4 "Body receiving the attached inertia";
  parameter BobLib.Records.VehicleDefn.EVBatInvMotDiff_DWBCStabar_DWBCStabarRecord pVehicle "Vehicle calibration";

  inner Modelica.Mechanics.MultiBody.World world(g = 0, enableAnimation = false, driveTrainMechanics3D = true)
    annotation(Placement(transformation(origin = {-90, -90}, extent = {{-10, -10}, {10, 10}})));

  BobLib.Chassis.Internal.Lite.MechanicalPorts vehicle(pChassis = pVehicle.chassis,
    initialCoordinates = {0.02, -0.03, 0.04, -0.02, 0.01}, initialAngles = {0.07, -0.1, 0.2})
    annotation(Placement(transformation(extent = {{-20, -20}, {20, 20}})));

  Modelica.Mechanics.MultiBody.Parts.Body attached(m = 2, r_CM = {0.03, -0.02, 0.01},
    I_11 = 0.02, I_22 = 0.03, I_33 = 0.04, animation = false)
    annotation(Placement(transformation(origin = {60, 0}, extent = {{-10, -10}, {10, 10}})));

  Modelica.Mechanics.MultiBody.Forces.WorldForceAndTorque load(animation = false,
    resolveInFrame = Modelica.Mechanics.MultiBody.Types.ResolveInFrameB.frame_b)
    annotation(Placement(transformation(origin = {60, 60}, extent = {{-10, -10}, {10, 10}})));

  Modelica.Mechanics.Translational.Sources.Position rackDrive(exact = true)
    annotation(Placement(transformation(origin = {-60, 0}, extent = {{-10, -10}, {10, 10}})));

  Modelica.Mechanics.Rotational.Sources.Torque restoring[5](each useSupport = false)
    annotation(Placement(transformation(origin = {0, -60}, extent = {{-10, -10}, {10, 10}}, rotation = 90)));
  Real bodyVelocity[17, 3];
  Real bodyOmega[17, 3];
  Real attachedVelocity[3];
  Real attachedOmega[3];
  Real energy;
  Real work(start = 0, fixed = true);
  Real energyError;
  parameter Real initialEnergy(fixed = false) "Initial mechanical energy in joules";

initial equation
  initialEnergy = energy;

equation
  connect(vehicle.body[bodyIndex], attached.frame_a) annotation(Line(points = {{20, 0}, {50, 0}}, color = {95, 95, 95}));
  connect(vehicle.body[1], load.frame_b) annotation(Line(points = {{20, 0}, {40, 0}, {40, 60}, {70, 60}}, color = {95, 95, 95}));
  connect(rackDrive.flange, vehicle.rack) annotation(Line(points = {{-50, 0}, {-20, 0}}, color = {0, 127, 0}));
  connect(restoring.flange, vehicle.suspension) annotation(Line(points = {{0, -50}, {0, -20}}, color = {0, 0, 0}));
  rackDrive.s_ref = 0.001*(1-cos(2*time));
  restoring.tau = -100*vehicle.q;
  load.force = {10*sin(time), 3, 2};
  load.torque = {0.1, 0.2*cos(time), 0.3};
  for i in 1:17 loop
    bodyVelocity[i, :] = vehicle.velocity+cross(vehicle.omega, vehicle.data.position[i, :])+vehicle.data.velocity[i, :];
    bodyOmega[i, :] = transpose(vehicle.data.rotation[i, :, :])*(vehicle.omega+vehicle.data.omega[i, :]);
  end for;
  attachedVelocity = der(attached.frame_a.r_0)+Frames.resolve1(attached.frame_a.R,
    cross(Frames.angularVelocity2(attached.frame_a.R), attached.r_CM));
  attachedOmega = Frames.angularVelocity2(attached.frame_a.R);
  energy = sum({0.5*vehicle.data.mass[i]*(bodyVelocity[i, :]*bodyVelocity[i, :])
    +0.5*bodyOmega[i, :]*(vehicle.data.inertia[i, :, :]*bodyOmega[i, :]) for i in 1:17})
    +50*(vehicle.q*vehicle.q)+0.5*attached.m*(attachedVelocity*attachedVelocity)
    +0.5*(0.02*attachedOmega[1]^2+0.03*attachedOmega[2]^2+0.04*attachedOmega[3]^2);
  der(work) = load.force*vehicle.velocity+load.torque*vehicle.omega+vehicle.rackForce*vehicle.rackVelocity;
  energyError = energy-initialEnergy-work;
  annotation(experiment(StopTime = 1, Tolerance = 1e-9, Interval = 0.002),
    Diagram(coordinateSystem(extent = {{-100, -100}, {100, 100}})));
end TestMechanicalPorts;
