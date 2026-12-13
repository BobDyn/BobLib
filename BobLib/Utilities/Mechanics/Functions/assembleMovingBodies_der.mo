within BobLib.Utilities.Mechanics.Functions;

function assembleMovingBodies_der "Directional derivative of coupled rigid-body inertia"

  import Modelica.Units.SI;
  input SI.Mass mass[:] "Body masses";
  input SI.Inertia bodyInertia[size(mass, 1), 3, 3] "CG tensors in each body's reference axes";
  input Real rotation[size(mass, 1), 3, 3] "Body reference axes to common moving-base axes";
  input SI.Position offset[size(mass, 1), 3] "Base origin to body CG in base axes";
  input Real linearJacobian[size(mass, 1), 3, :] "Relative CG velocity per local independent speed";
  input Real angularJacobian[size(
    mass,
    1), 3, size(linearJacobian, 3)] "Relative angular velocity per local independent speed";
  input SI.AngularVelocity angularVelocity[size(mass, 1), 3] "Absolute body angular velocities in base axes";
  input SI.Acceleration linearBias[size(
    mass,
    1), 3] "CG acceleration with zero base acceleration and local speed derivatives";
  input SI.AngularAcceleration angularBias[size(
    mass,
    1), 3] "Angular acceleration with zero base angular acceleration and local speed derivatives";
  input SI.Force force[size(mass, 1), 3] "Applied CG forces in base axes, including gravity";
  input SI.Torque moment[size(mass, 1), 3] = zeros(size(mass, 1), 3) "Applied CG moments in base axes";
  input Real der_mass[size(mass, 1)] "Directional derivative of body masses";
  input Real der_bodyInertia[size(mass, 1), 3, 3] "Directional derivative of CG tensors in each body's reference axes";
  input Real der_rotation[size(
    mass,
    1), 3, 3] "Directional derivative of body reference axes to common moving-base axes";
  input Real der_offset[size(mass, 1), 3] "Directional derivative of base origin to body CG in base axes";
  input Real der_linearJacobian[size(
    mass,
    1), 3, size(linearJacobian, 3)] "Directional derivative of relative CG velocity per local independent speed";
  input Real der_angularJacobian[size(
    mass,
    1), 3, size(linearJacobian, 3)] "Directional derivative of relative angular velocity per local independent speed";
  input Real der_angularVelocity[size(
    mass,
    1), 3] "Directional derivative of absolute body angular velocities in base axes";
  input Real der_linearBias[size(
    mass,
    1), 3] "Directional derivative of CG acceleration with zero base acceleration and local speed derivatives";
  input Real der_angularBias[size(
    mass,
    1), 3] "Directional derivative of angular acceleration with zero base angular acceleration and local speed derivatives";
  input Real der_force[size(mass, 1), 3] "Directional derivative of applied CG forces in base axes, including gravity";
  input Real der_moment[size(mass, 1), 3] "Directional derivative of applied CG moments in base axes";
  output Real der_massMatrix[6+size(
    linearJacobian,
    3), 6+size(linearJacobian, 3)] "Directional derivative of generalized inertia";
  output Real der_bias[6+size(linearJacobian, 3)] "Directional derivative of projected bias";

  external "C" BobLib_assembleMovingBodies_der(size(mass, 1), size(linearJacobian, 3),
    mass, bodyInertia, rotation, offset, linearJacobian, angularJacobian, angularVelocity, linearBias, angularBias, force, moment,
    der_mass, der_bodyInertia, der_rotation, der_offset, der_linearJacobian, der_angularJacobian, der_angularVelocity, der_linearBias, der_angularBias, der_force, der_moment, der_massMatrix, der_bias)
    annotation(Include = "#include \"BobLibMovingBodies.h\"", IncludeDirectory = "modelica://BobLib/Resources/Include");
end assembleMovingBodies_der;
