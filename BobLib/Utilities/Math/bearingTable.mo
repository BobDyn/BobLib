within BobLib.Utilities.Math;

pure function bearingTable "Validate passive bearing curves and extend unused capacity"
  input Real table[:, 2] "Signed deflection and resisting load in SI units";
  input Integer activePoints = size(table, 1) "Number of calibrated rows";
  output Real extended[size(table, 1), 2] "Validated curve with linear continuation";

protected
  Boolean hasOrigin "Whether the active rows include the unloaded neutral pose";

algorithm
  extended := extendLinearTable(table, activePoints);
  hasOrigin := false;
  for i in 1:activePoints loop
    assert(abs(table[i, 1]) < Modelica.Constants.inf and abs(table[i, 2]) < Modelica.Constants.inf,
      "Bearing curve values must be finite");
    hasOrigin := hasOrigin or (table[i, 1] == 0 and table[i, 2] == 0);

    if i > 1 then
      assert(table[i, 2] > table[i - 1, 2], "Bearing curves require positive tangent stiffness");
    end if;
  end for;
  assert(hasOrigin, "Bearing curves must contain the unloaded origin (0,0)");
  annotation(Inline = false, Documentation(info = "<html><p>Strictly increasing deflection and load, with an explicit unloaded origin, define a passive elastic bearing. End segments extrapolate linearly with finite positive stiffness. Curves may be asymmetric. Unused rows are ignored.</p></html>"));
end bearingTable;
