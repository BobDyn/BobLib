within;
package CompactVehicleReference "Matched compact vehicle reference fixtures"
  model Run

    BobLib.Experiments.Standards.VehicleFMICompact vehicle(headless=true, initialVel=8);

  equation
    vehicle.steeringAngleCommand = 0.03*sin(time);
    vehicle.acceleratorPedalCommand = if time<0.5 then 0.05 else 0;
    vehicle.brakePedalCommand = if time<0.5 then 0 else 0.1;
  end Run;
  model Reference

    extends BobLib.Experiments.Standards.VehicleFMI(headless = true, initialVel = 8,
      chassis(chassisReferencePosition = {-0.810146083618726, 1.742472521734604e-6, 0.281770875605249},
        chassisReferenceAngles = {0, 0.00104599750922714, 0},
        fixInitialSuspensionAngles = true,
        initialFrontLeftLowerArmAngle = 0.0125840337509824,
        initialFrontRightLowerArmAngle = -0.0125840337509825,
        initialRearLeftLowerArmAngle = 0.00868319343639186,
        initialRearRightLowerArmAngle = -0.00868319343639172,
        redeclare model FrameModel = BobLib.Chassis.Body.FrameCompX(torsionalRevolute(phi(start = 0, fixed = true)))));
  end Reference;
  model Comparison

    parameter BobLib.Drivelines.Types.DifferentialArchitecture differential = BobLib.Drivelines.Types.DifferentialArchitecture.ClutchLSD "Differential under comparison";
    parameter BobLib.Brakes.Types.Placement frontBrake = BobLib.Brakes.Types.Placement.Outboard "Front brake location";
    parameter BobLib.Brakes.Types.Placement rearBrake = BobLib.Brakes.Types.Placement.Outboard "Rear brake location";
    parameter Boolean rotors = false "Spatial rotor inertia policy" annotation(choices(checkBox = true));
    BobLib.Experiments.Standards.VehicleFMICompact candidate(headless=true, initialVel=8,
      differentialArchitecture = differential,
      frontBrakePlacement = frontBrake,
      rearBrakePlacement = rearBrake,
      includeRotorEffects = rotors);
    Reference reference(
      differentialArchitecture = differential,
      frontBrakePlacement = frontBrake,
      rearBrakePlacement = rearBrake,
      includeRotorEffects = rotors);
    Real positionError[3] = candidate.chassis.chassisFrame.r_0-reference.chassis.chassisFrame.r_0;
    Real velocityError[3] = candidate.chassis.bodyVelocity-reference.chassis.bodyVelocity;
    Real omegaError[3] = candidate.chassis.bodyAngularVelocity-reference.chassis.bodyAngularVelocity;
    Real loadError[4] = {candidate.Fz_FL-reference.Fz_FL, candidate.Fz_FR-reference.Fz_FR, candidate.Fz_RL-reference.Fz_RL, candidate.Fz_RR-reference.Fz_RR};
    Real steeringTorqueError = candidate.handwheelTorque-reference.handwheelTorque;

  equation
    candidate.steeringAngleCommand = 0.03*sin(time);
    candidate.acceleratorPedalCommand = if time<0.5 then 0.05 else 0;
    candidate.brakePedalCommand = if time<0.5 then 0 else 0.1;
    reference.steeringAngleCommand = candidate.steeringAngleCommand;
    reference.acceleratorPedalCommand = candidate.acceleratorPedalCommand;
    reference.brakePedalCommand = candidate.brakePedalCommand;
  end Comparison;
  model ReferenceRun

    Reference vehicle;

  equation
    vehicle.steeringAngleCommand = 0.03*sin(time);
    vehicle.acceleratorPedalCommand = if time<0.5 then 0.05 else 0;
    vehicle.brakePedalCommand = if time<0.5 then 0 else 0.1;
  end ReferenceRun;
end CompactVehicleReference;
