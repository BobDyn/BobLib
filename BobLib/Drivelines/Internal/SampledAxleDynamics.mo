within BobLib.Drivelines.Internal;
model SampledAxleDynamics "Rigid two-wheel driveline with sampled friction dynamics"

  import Modelica.Units.SI;
  parameter BobLib.Records.VehicleRecord.Drivelines.RearFinalDriveDifferentialRecord pDriveline "Shared final-drive, differential and halfshaft calibration";
  parameter SI.Inertia wheelInertia[2] = {1, 1} "Left and right wheel spin inertias";
  parameter SI.Inertia inputSideInertia = 0 "Upstream rotor inertia referred to the final-drive input shaft";
  parameter BobLib.Drivelines.Types.DifferentialArchitecture differentialArchitecture = BobLib.Drivelines.Types.DifferentialArchitecture.ClutchLSD "Torque-sharing architecture" annotation(Evaluate = true);
  parameter SI.Time samplePeriod = 1/1000 "Wheel and friction integration interval";
  parameter SI.AngularVelocity initialSpeed[2] = zeros(2) "Initial left and right wheel speeds";
  input SI.Torque inputTorque "Applied torque at the final-drive input shaft";
  input SI.Torque roadTorque[2] "Signed external wheel torques excluding drive and brakes";
  input SI.Torque brakeCapacity[2] "Nonnegative wheel-side brake capacities";
  discrete output SI.AngularVelocity speed[2](
    start = initialSpeed,
    each fixed = false) "Wheel speeds at sample boundaries";
  discrete output SI.Torque brakeTorque[2](
    each start = 0,
    each fixed = false) "Signed resisting brake torques over the completed interval";
  discrete output SI.Torque lockTorque(start = 0, fixed = false) "Differential transfer torque added to the left wheel";
  output SI.AngularVelocity inputSpeed "Final-drive input speed";

protected
  final parameter SI.Inertia M[2, 2] = reflectedAxleInertia(
    pDriveline,
    wheelInertia,
    inputSideInertia) "Wheel-coordinate inertia including cross-wheel coupling";
  discrete SI.Torque heldTorque[2](each start = 0, each fixed = false);
  discrete SI.Torque heldCapacity[3](each start = 0, each fixed = false);
  discrete Real heldSlidingRatio(start = 1, fixed = false);
  discrete SI.Torque friction[3](each start = 0, each fixed = false);
  SI.Torque capacity;
  Real slidingRatio;

initial equation
  assert(samplePeriod > 0, "samplePeriod must be positive");
  assert(
    differentialArchitecture <> BobLib.Drivelines.Types.DifferentialArchitecture.Locked or abs(initialSpeed[1] - initialSpeed[2]) < 1e-10,
    "A spool requires consistent initial wheel speeds");

equation
  inputSpeed = pDriveline.inputRatio*sum(speed)/2;
(
    capacity,
    slidingRatio) = differentialCapacity(
      pDriveline.differential,
      differentialArchitecture,
      pDriveline.inputRatio*inputTorque);

algorithm
  when initial() then
    speed := initialSpeed;
    friction := zeros(3);
    brakeTorque := zeros(2);
    lockTorque := 0;
    heldTorque := fill(pDriveline.inputRatio*inputTorque/2, 2) + roadTorque;
    heldCapacity := cat(1, brakeCapacity, {capacity});
    heldSlidingRatio := slidingRatio;
  elsewhen sample(samplePeriod, samplePeriod) then
    (speed, friction) := advanceAxle(M, pre(speed), pre(heldTorque), pre(heldCapacity), pre(heldSlidingRatio),
      differentialArchitecture == BobLib.Drivelines.Types.DifferentialArchitecture.Locked, samplePeriod);
    brakeTorque := friction[1:2];
    lockTorque := -friction[3];
    heldTorque := fill(pDriveline.inputRatio*inputTorque/2, 2) + roadTorque;
    heldCapacity := cat(1, brakeCapacity, {capacity});
    heldSlidingRatio := slidingRatio;
  end when;
  annotation(Icon(graphics = {
    Rectangle(extent = {{-100, 60}, {100, -60}}, lineColor = {64, 64, 64}, fillColor = {235, 235, 235}, fillPattern = FillPattern.Solid),
    Line(points = {{-80, -20}, {-40, -20}, {-40, 0}, {0, 0}, {0, 20}, {80, 20}}, color = {0, 0, 127}),
    Text(extent = {{-150, 100}, {150, 70}}, textString = "%name", lineColor = {0, 0, 255})}),
    Documentation(info = "<html><p>Owns the two wheel-speed states and samples road, drive and brake inputs at the start of each interval. Final-drive gearing, carrier inertia and halfshaft inertia are reduced into a coupled two-coordinate mass matrix. Differential capacity uses the sampled commanded carrier torque, including the shared drive/coast sign convention. This approximation does not solve the dependence of capacity on upstream inertial reaction within the interval.</p><p>This signal-level component is intended for a reduced vehicle integrator. Wheel inertias are included here and must be excluded from a second wheel-speed integration. Shaft windup, moving-carrier and gyroscopic effects, housing reactions and brake-placement transport require the surrounding vehicle formulation. The existing flange-based assembly retains those spatial paths. This component has no real-time qualification.</p></html>"));
end SampledAxleDynamics;
