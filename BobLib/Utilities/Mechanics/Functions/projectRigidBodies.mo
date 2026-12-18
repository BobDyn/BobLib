within BobLib.Utilities.Mechanics.Functions;

function projectRigidBodies "Assemble rigid-body contributions to independent-speed equations"

  import Modelica.Units.SI;

  input SI.Mass mass[:] "Rigid body masses";
  input SI.Inertia inertia[size(mass, 1), 3, 3] "Inertia about each CG resolved in the common resolution axes";
  input Real linearJacobian[size(mass, 1), 3, :] "CG velocity per independent speed in the common resolution axes";
  input Real angularJacobian[size(
    mass,
    1), 3, size(linearJacobian, 3)] "Angular velocity per independent speed in the common resolution axes";
  input SI.AngularVelocity angularVelocity[size(
    mass,
    1), 3] "Body angular velocities resolved in the common resolution axes";
  input SI.Acceleration linearBias[size(
    mass,
    1), 3] "CG acceleration at zero independent-speed derivative in the common resolution axes";
  input SI.AngularAcceleration angularBias[size(
    mass,
    1), 3] "Angular acceleration at zero independent-speed derivative in the common resolution axes";
  input SI.Force force[size(
    mass,
    1), 3] = zeros(
      size(mass, 1),
      3) "Applied force at each CG in the common resolution axes, including gravity when required";
  input SI.Torque moment[size(
    mass,
    1), 3] = zeros(size(mass, 1), 3) "Applied moment about each CG in the common resolution axes";
  output Real massMatrix[size(
    linearJacobian,
    3), size(linearJacobian, 3)] "Generalized inertia, with units set by the independent speeds";
  output Real bias[size(linearJacobian, 3)] "Generalized inertial force at zero independent-speed derivative";
  output Real appliedForce[size(linearJacobian, 3)] "Applied generalized force conjugate to the independent speeds";

algorithm
  massMatrix := zeros(size(linearJacobian, 3), size(linearJacobian, 3));
  bias := zeros(size(linearJacobian, 3));
  appliedForce := zeros(size(linearJacobian, 3));
  for i in 1:size(mass, 1) loop
    massMatrix := massMatrix + mass[i]*transpose(linearJacobian[i, :, :])*linearJacobian[i, :, :] + transpose(angularJacobian[i, :, :])*inertia[i, :, :]*angularJacobian[i, :, :];
    bias := bias + transpose(linearJacobian[i, :, :])*(mass[i]*linearBias[i, :]) + transpose(angularJacobian[i, :, :])*(inertia[i, :, :]*angularBias[i, :] + cross(angularVelocity[i, :], inertia[i, :, :]*angularVelocity[i, :]));
    appliedForce := appliedForce + transpose(linearJacobian[i, :, :])*force[i, :] + transpose(angularJacobian[i, :, :])*moment[i, :];
  end for;
  annotation(Inline = true, Documentation(info = "<html>
<p>For independent speeds <code>u</code>, the kinematic mapping supplies
<code>aCG[i] = linearJacobian[i]*der(u) + linearBias[i]</code> and
<code>alpha[i] = angularJacobian[i]*der(u) + angularBias[i]</code>.
This function projects the bodies' Newton-Euler equations into
<code>massMatrix*der(u) + bias = appliedForce</code>. Contributions from bodies
sharing the same speed vector add directly, including off-diagonal coupling.</p>
<p>All spatial vectors and the CG inertia tensor use one common orthonormal basis. A moving basis is valid when the supplied
accelerations include its transport terms and angular velocities are absolute.
The mapping owns coordinate selection, constraint closure and acceleration bias.
The caller owns force laws, any additional states and the assembled equation solve.
A force away from the CG contributes its moment about the CG. Gravity is an
explicit applied force. Mixed translational and rotational speeds give mixed
units across the generalized arrays.</p>
<p>The function applies to rigid-body systems with a regular local kinematic
mapping. It does not eliminate arbitrary constraints or supply contact, friction,
flexible-body or actuator laws.</p>
</html>"));
end projectRigidBodies;
