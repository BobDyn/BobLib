within BobLibTest.Chassis.Suspension.Components;
model TestBellcrank2Motion "Analytic constant-speed bellcrank pickup trajectories"

  extends TestBellcrank2(rodEndSpeed = 2);

equation

  // The rod end turns about the pivot axis at 2 rad/s, so the rod length holds
  // the bellcrank in its reference pose relative to the rod end. All pickups
  // therefore rotate rigidly at 2 rad/s on the initial branch.
  assert(max(abs(bellcrank.pickupFrame1.r_0 -
    {0.1*cos(2*time), 0.1*sin(2*time), 0})) < 1e-7,
    "First bellcrank pickup must follow its analytic circular trajectory");
  assert(max(abs(bellcrank.pickupFrame2.r_0 -
    {0.1*(cos(2*time)-sin(2*time)), 0.1*(sin(2*time)+cos(2*time)), 0})) < 1e-7,
    "Second bellcrank pickup must preserve its phase and radius");
  annotation(experiment(StopTime = 1, Tolerance = 1e-8, Interval = 0.01),
    Documentation(info = "<html><p>Checks each external pickup position against an independent constant-speed rotation solution. Inherits the component fixture diagram. The other loop solution would put the first pickup 127 deg away, so these checks also fail if the bellcrank leaves its initial branch.</p></html>"));
end TestBellcrank2Motion;
