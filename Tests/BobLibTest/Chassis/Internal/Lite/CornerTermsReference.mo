within BobLibTest.Chassis.Internal.Lite;
model CornerTermsReference "Compact corner loads compared with independent constrained bodies"

  import Modelica.Mechanics.MultiBody.Frames;
  extends BobLibTest.Chassis.Internal.MinimalCoordinates.TestMovingCorner;
  BobLib.Chassis.Internal.Lite.CornerData data;
  Real massMatrix[8, 8];
  Real bias[8];
  Real appliedForce[4, 3];
  Real appliedMoment[4, 3];
  Real acceleration[8];
  Real generalizedLoad[8];
  Real compactForceError[3];
  Real compactMomentError[3];
  Real compactTorqueError;
  Real compactRackError;
  Real symmetryError[8, 8];
  Real compactWheelError[3];

algorithm
  data := BobLib.Chassis.Internal.Lite.exactCorner(
    reference.lowerJoint_i.phi, steering.s, reference.lowerJoint_i.w, steering.v,
    pGeometry, rack,
    {pMasses.lcaMass.rCM, pMasses.ucaMass.rCM, pMasses.unsprungMass.rCM, pMasses.tieMass.rCM});
  (massMatrix, bias) := BobLib.Chassis.Internal.Lite.cornerTerms(data, pMasses,
    zeros(3), Frames.angularVelocity2(base.frame_b.R),
    Frames.resolve2(base.frame_b.R, {0, 0, -world.g}), appliedForce, appliedMoment);

equation
  appliedForce[1:2, :] = zeros(2, 3);
  appliedForce[3, :] = Frames.resolve2(base.frame_b.R, force);
  appliedForce[4, :] = zeros(3);
  appliedMoment[1:2, :] = zeros(2, 3);
  appliedMoment[3, :] = Frames.resolve2(base.frame_b.R, moment)
    +cross(data.wheel-data.position[3, :], appliedForce[3, :]);
  appliedMoment[4, :] = zeros(3);
  acceleration[1:3] = Frames.resolve2(base.frame_b.R, der(der(base.frame_b.r_0)));
  acceleration[4:6] = der(Frames.angularVelocity2(base.frame_b.R));
  acceleration[7] = der(reference.lowerJoint_i.w);
  acceleration[8] = steering.a;
  generalizedLoad = massMatrix*acceleration+bias;
  compactForceError = generalizedLoad[1:3]+referenceForce;
  compactMomentError = generalizedLoad[4:6]+referenceMoment;
  compactTorqueError = generalizedLoad[7]-reference.lowerJoint_i.axis.tau;
  compactRackError = generalizedLoad[8]-tie.frame_a.f[2];
  symmetryError = massMatrix-transpose(massMatrix);
  compactWheelError = base.frame_b.r_0+Frames.resolve1(base.frame_b.R, data.wheel)-wheelCenter.frame_b.r_0;
end CornerTermsReference;
