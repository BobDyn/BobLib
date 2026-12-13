within BobLib.Drivelines.Internal;
function advanceAxle "Bounded backward-Euler wheel, brake and differential update"

  import Modelica.Units.SI;
  input SI.Inertia M[2, 2] "Symmetric positive definite wheel-coordinate inertia";
  input SI.AngularVelocity previousSpeed[2] "Wheel speeds at the start of the interval";
  input SI.Torque appliedTorque[2] "External wheel-coordinate torques excluding brakes and differential friction";
  input SI.Torque capacity[3] "Left brake, right brake and static differential transfer capacities";
  input Real slidingRatio "Differential sliding capacity divided by static capacity";
  input Boolean spool "Enforce equal output speeds";
  input SI.Time interval "Positive integration interval";
  output SI.AngularVelocity speed[2] "Wheel speeds at the end of the interval";
  output SI.Torque friction[3] "Signed resisting left brake, right brake and differential torques";

protected
  Real B[3, 2] = [1, 0; 0, 1; 1, -1];
  Real inverseM[2, 2];
  Real A[3, 3];
  Real determinant;
  Real smallDet;
  Real speedTolerance;
  Real torqueTolerance;
  Real slip[3];
  Real rhs[3];
  Integer mode[3];
  Integer freeIndex[3];
  Integer count;
  Integer code;
  Boolean valid;
  Boolean found;
  SI.AngularVelocity freeSpeed[2];
  SI.AngularVelocity candidate[2];
  SI.Torque trial[3];
  SI.Torque dynamicCapacity[3];
  SI.Energy score;
  SI.Energy best;
  SI.Inertia totalInertia;
  SI.Torque required;
  SI.Torque totalBrake;
  SI.Torque brakeSum;
  SI.AngularVelocity commonSpeed;
  SI.Torque stoppingTorque[2];
  SI.Torque lowerTransfer;
  SI.Torque upperTransfer;

algorithm
  determinant := M[1, 1]*M[2, 2] - M[1, 2]*M[2, 1];
  assert(interval > 0 and M[1, 1] > 0 and M[2, 2] > 0 and determinant > 0 and
    abs(M[1, 2] - M[2, 1]) <= 1e-12*max(1, max(abs(M))) and min(capacity) >= 0 and
    slidingRatio > 0 and slidingRatio <= 1, "Invalid sampled axle inputs");
  inverseM := [M[2, 2], -M[1, 2]; -M[2, 1], M[1, 1]]/determinant;
  freeSpeed := previousSpeed + interval*inverseM*appliedTorque;
  speed := freeSpeed;
  friction := zeros(3);

  if spool then
    totalInertia := sum(M);
    commonSpeed := sum(M*previousSpeed + interval*appliedTorque)/totalInertia;
    required := commonSpeed*totalInertia/interval;
    totalBrake := capacity[1] + capacity[2];
    brakeSum := min(totalBrake, max(-totalBrake, required));
    speed := fill(commonSpeed - interval*brakeSum/totalInertia, 2);

    if totalBrake > 0 then
      friction[1:2] := brakeSum*capacity[1:2]/totalBrake;
    end if;
    friction[3] := appliedTorque[1] - friction[1] - M[1, :]*(speed - previousSpeed)/interval;
  else

    // At rest the three sticking constraints have rank two. Choose the
    // minimum-norm feasible reaction instead of introducing an internal preload.
    stoppingTorque := M*freeSpeed/interval;
    lowerTransfer := max(-capacity[3], max(stoppingTorque[1] - capacity[1], -stoppingTorque[2] - capacity[2]));
    upperTransfer := min(capacity[3], min(stoppingTorque[1] + capacity[1], -stoppingTorque[2] + capacity[2]));

    if lowerTransfer <= upperTransfer then
      friction[3] := min(upperTransfer, max(lowerTransfer, (stoppingTorque[1] - stoppingTorque[2])/3));
      friction[1] := stoppingTorque[1] - friction[3];
      friction[2] := stoppingTorque[2] + friction[3];
      speed := zeros(2);
      return;
    end if;
    A := interval*B*inverseM*transpose(B);
    dynamicCapacity := capacity .* {1, 1, slidingRatio};
    speedTolerance := 1e-10*max(1, max(abs(freeSpeed)));
    torqueTolerance := 1e-9*max(1, max(capacity));
    found := false;
    best := Modelica.Constants.inf;

    // Three friction elements each have negative slip, sticking or positive slip.
    for combination in 0:26 loop
      code := combination;
      count := 0;
      trial := zeros(3);
      freeIndex := zeros(3);
      for i in 1:3 loop
        mode[i] := mod(code, 3) - 1;
        code := div(code, 3);

        if mode[i] == 0 then
          count := count + 1;
          freeIndex[count] := i;
        else
          trial[i] := mode[i]*dynamicCapacity[i];
        end if;
      end for;
      valid := count <= 2;
      rhs := B*freeSpeed - A*trial;

      if count == 1 then
        trial[freeIndex[1]] := rhs[freeIndex[1]]/A[freeIndex[1], freeIndex[1]];
      elseif count == 2 then
        smallDet := A[freeIndex[1], freeIndex[1]]*A[freeIndex[2], freeIndex[2]] - A[freeIndex[1], freeIndex[2]]^2;
        valid := smallDet > 0;

        if valid then
          trial[freeIndex[1]] := (rhs[freeIndex[1]]*A[freeIndex[2], freeIndex[2]] - rhs[freeIndex[2]]*A[freeIndex[1], freeIndex[2]])/smallDet;
          trial[freeIndex[2]] := (rhs[freeIndex[2]]*A[freeIndex[1], freeIndex[1]] - rhs[freeIndex[1]]*A[freeIndex[1], freeIndex[2]])/smallDet;
        end if;
      end if;
      candidate := freeSpeed - interval*inverseM*transpose(B)*trial;
      slip := B*candidate;
      for i in 1:3 loop
        valid := valid and (if mode[i] == 0 then abs(trial[i]) <= capacity[i] + torqueTolerance and abs(slip[i]) <= speedTolerance
          else mode[i]*slip[i] >= -speedTolerance);
      end for;
      score := candidate*M*candidate/2;

      if valid and (not found or score < best) then
        found := true;
        best := score;
        speed := candidate;
        friction := trial;
      end if;
    end for;
    assert(found, "Sampled axle friction solve has no admissible mode");
  end if;
  annotation(Documentation(info = "<html><p>Advances two coupled wheel speeds with piecewise-constant external torque and friction capacity. Up to 27 mode combinations are evaluated with linear systems of order at most two. Brakes use equal static and sliding capacity. Differential static and sliding capacities remain distinct. The spool branch projects angular momentum onto equal wheel speeds and shares static brake reaction in proportion to brake capacity.</p><p>Road and drive torques are held over the interval. Tire-state integration, torque-dependent capacity coupling and moving-carrier dynamics remain the responsibility of the caller. The method introduces backward-Euler numerical damping and requires vehicle-level correlation.</p></html>"));
end advanceAxle;
