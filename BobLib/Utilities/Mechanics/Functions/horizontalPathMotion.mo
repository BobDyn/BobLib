within BobLib.Utilities.Mechanics.Functions;

function horizontalPathMotion

  import Modelica.Units.SI;

  input SI.Velocity velocity[3] "Reference-point inertial velocity resolved in world axes";
  input SI.Acceleration acceleration[3] "Reference-point inertial acceleration resolved in world axes, not specific force";
  input SI.Velocity minimumSpeed = 0.1 "Minimum horizontal speed for a defined path tangent";
  output SI.Velocity speed "Speed projected onto the world x-y plane";
  output SI.Acceleration tangentialAcceleration "Acceleration along the horizontal velocity";
  output SI.Acceleration normalAcceleration "Horizontal acceleration to the left of the velocity";
  output Real curvature(unit = "1/m") "Signed curvature of the reference-point path projected onto world x-y";
  output SI.AngularVelocity courseRate "Rotation rate of the horizontal velocity direction, not body-axis yaw rate";
  output Boolean valid "True when speed is sufficient to define the path quantities";

algorithm
  assert(minimumSpeed > 0, "minimumSpeed must be positive");
  speed := sqrt(velocity[1]^2 + velocity[2]^2);
  valid := speed >= minimumSpeed;

  if valid then
    tangentialAcceleration := (velocity[1]*acceleration[1] + velocity[2]*acceleration[2])/speed;
    normalAcceleration := (velocity[1]*acceleration[2] - velocity[2]*acceleration[1])/speed;
    curvature := normalAcceleration/(speed*speed);
    courseRate := normalAcceleration/speed;
  else
    tangentialAcceleration := 0;
    normalAcceleration := 0;
    curvature := 0;
    courseRate := 0;
  end if;
  annotation(Documentation(info = "<html>
<p>Measures the horizontal projection of one material point's trajectory directly
from inertial velocity and acceleration. No steady-state or small-roll assumption
is required. Positive normal acceleration and curvature denote left turns about
world +z. Vertical velocity and acceleration are deliberately excluded.</p>
<p>This is a world-horizontal measurement, not a road-surface measurement on a
banked road. Below minimumSpeed the path direction is undefined: consumers must
honor valid=false, rather than interpreting the zero placeholders as straight-line
motion. Averaging these instantaneous quantities is distinct from taking a ratio
of averaged yaw and speed.</p>
</html>"));
end horizontalPathMotion;
