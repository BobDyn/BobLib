within BobLib.Utilities.Mechanics.Functions;
pure function assembleRelativeBodies "Moving-base transport and rigid-body projection in one evaluation"
  input Real mass[:] "Body masses";
  input Real inertia[size(mass, 1), 3, 3] "CG inertia tensors in body reference axes";
  input Real rotation[size(mass, 1), 3, 3] "Body reference axes to base axes";
  input Real offset[size(mass, 1), 3] "CG offsets from base origin";
  input Real linearJacobian[size(mass, 1), 3, :] "Relative CG velocity per local speed";
  input Real angularJacobian[size(mass, 1), 3, size(linearJacobian, 3)] "Relative angular velocity per local speed";
  input Real relativeVelocity[size(mass, 1), 3] "Relative CG velocities in base axes";
  input Real relativeOmega[size(mass, 1), 3] "Relative angular velocities in base axes";
  input Real relativeLinearBias[size(mass, 1), 3] "Relative CG acceleration at zero local acceleration";
  input Real relativeAngularBias[size(mass, 1), 3] "Relative angular acceleration at zero local acceleration";
  input Real baseOmega[3] "Base angular velocity in base axes";
  input Real gravity[3] "Gravity acceleration in base axes";
  input Real force[size(mass, 1), 3] "Applied CG forces excluding gravity in base axes";
  input Real moment[size(mass, 1), 3] "Applied CG moments in base axes";
  output Real massMatrix[6+size(linearJacobian, 3), 6+size(linearJacobian, 3)];
  output Real bias[6+size(linearJacobian, 3)];

  external "C" BobLib_assembleRelativeBodies(size(mass, 1), size(linearJacobian, 3),
    mass, inertia, rotation, offset, linearJacobian, angularJacobian,
    relativeVelocity, relativeOmega, relativeLinearBias, relativeAngularBias,
    baseOmega, gravity, force, moment, massMatrix, bias)
    annotation(Include = "#include \"BobLibRelativeBodies.h\"", IncludeDirectory = "modelica://BobLib/Resources/Include");
  annotation(Documentation(info = "<html><p>Adds moving-base centripetal, Coriolis and angular transport terms before calling the shared spatial inertia projection. Scratch storage is on the stack and the output arrays belong to the caller. All vectors use the common base axes. The acceleration convention matches assembleMovingBodies.</p></html>"));
end assembleRelativeBodies;
