within BobLibTest.Chassis;
model TestIndependentCoordinates "Full vehicle using independent-coordinate suspension mechanics"

  extends BobLib.Experiments.Standards.VehicleSim(
    headless = true,
    driver(targetVel = 15, steerStart = 20),
    redeclare BobLib.Chassis.IndependentCoordinates chassis(
      redeclare record ChassisRecord = VehicleRecord.ChassisRecord,
      pChassis = pVehicle.chassis,
      chassisReferencePosition = pInitialization.chassisReferencePosition,
      chassisReferenceAngles = pInitialization.chassisReferenceAngles,
      fixInitialSuspensionAngles = true,
      initialFrontLeftLowerArmAngle = pInitialization.frontLeftLowerArmAngle,
      initialFrontRightLowerArmAngle = pInitialization.frontRightLowerArmAngle,
      initialRearLeftLowerArmAngle = pInitialization.rearLeftLowerArmAngle,
      initialRearRightLowerArmAngle = pInitialization.rearRightLowerArmAngle));
end TestIndependentCoordinates;
