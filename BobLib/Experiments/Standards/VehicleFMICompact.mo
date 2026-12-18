within BobLib.Experiments.Standards;
model VehicleFMICompact "FMI boundary with Compact chassis mechanics"

  extends VehicleFMI(
    redeclare model ChassisModel = BobLib.Chassis.Compact,
    chassis(
      chassisReferencePosition = {-0.810146083618726, 1.742472521734604e-6, 0.281770875605249},
      chassisReferenceAngles = {0, 0.00104599750922714, 0},
      initialFrontLeftLowerArmAngle = 0.0125840337509824,
      initialFrontRightLowerArmAngle = -0.0125840337509825,
      initialRearLeftLowerArmAngle = 0.00868319343639186,
      initialRearRightLowerArmAngle = -0.00868319343639172));
  annotation(Documentation(info = "<html><p>Parallel FMI entry point selecting Compact. Plant wiring, calibration records and driver boundary are inherited from VehicleFMI. The compact chassis is experimental. The FMI starting pose is the preserved prototype pose and must be recomputed for other calibrations.</p></html>"));
end VehicleFMICompact;
