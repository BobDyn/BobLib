within BobLib.Records.VehicleRecord.Transmissions;
record SpeedScheduledTransmissionRecord

  "Speed schedule upstream of the fixed final reduction"
  import SI = Modelica.Units.SI;

  parameter Integer nGears(min = 2) = 2 "Number of forward ratios";
  parameter Real gearRatios[nGears] = {2, 1} "Input to output ratios in ascending gear order";
  parameter SI.Velocity upshiftSpeeds[nGears - 1] = {12} "Upshift thresholds";
  parameter SI.Velocity downshiftSpeeds[nGears - 1] = {10} "Downshift thresholds";
  parameter Integer initialGear(min = 1, max = nGears) = 1 "Initial selection inside a hysteresis band";
  parameter SI.Radius wheelRadius(min = 1e-6) = 0.2045 "Rolling radius at the driven axle";
  parameter SI.Time shiftTime(min = 1e-6) = 0.1 "Ratio response time constant";
  annotation(Documentation(info = "<html><p>The overall reduction is the product of the selected gear ratio and the fixed reduction. Speeds refer to the driven wheels.</p></html>"));
end SpeedScheduledTransmissionRecord;
