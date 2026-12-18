within BobLib.Utilities.Math;

pure function bearingInterval "Active linear segment, with end-segment extrapolation"
  input Real u "Signed SI deflection";
  input Real table[:, 2] "Validated SI deflection/load curve";
  input Integer points "Number of active rows";
  output Integer segment "First row of active segment; right segment at an interior knot";

algorithm
  segment := 1;
  for i in 2:points - 1 loop

    if u >= table[i, 1] then
      segment := i;
    end if;
  end for;
  annotation(Inline = false);
end bearingInterval;
