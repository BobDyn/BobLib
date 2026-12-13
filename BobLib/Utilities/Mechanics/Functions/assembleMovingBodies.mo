within BobLib.Utilities.Mechanics.Functions;

function assembleMovingBodies "Coupled base and local-coordinate rigid-body inertia"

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
  output Real massMatrix[6+size(
    linearJacobian,
    3), 6+size(linearJacobian, 3)] "Inertia for base translation, base rotation and local independent speeds";
  output Real bias[6+size(linearJacobian, 3)] "Projected inertial bias minus applied loads";

  external "C" BobLib_assembleMovingBodies(size(mass, 1), size(linearJacobian, 3), mass,
    bodyInertia, rotation, offset, linearJacobian, angularJacobian, angularVelocity,
    linearBias, angularBias, force, moment, massMatrix, bias)
    annotation(Include = "#include \"BobLibMovingBodies.h\"", IncludeDirectory = "modelica://BobLib/Resources/Include");
  annotation(derivative = assembleMovingBodies_der, Documentation(info = "<html><p>Augments each local velocity mapping with base translation and rotation. The resulting spatial mappings are Jv = [I, -skew(r), JvLocal] and Jw = [0, I, JwLocal]. Summed Newton-Euler projections give massMatrix*a + bias, where a contains absolute base translational acceleration resolved in base axes, base angular acceleration and local speed derivatives. Transport terms belong in the supplied biases. The first six resulting loads are the resultant base wrench, followed by the local generalized loads.</p><p>The native calculation uses fixed-size local scratch arrays and caller-owned output storage. It retains all supplied body inertia, gyroscopic terms and force projections. Body ownership, force laws and kinematic mappings remain with the calling model.</p></html>"));
end assembleMovingBodies;
