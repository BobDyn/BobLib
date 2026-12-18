within BobLib.Utilities.Math;

pure function bearingCenterStiffness "Mean one-sided tangent stiffness at the unloaded origin"
  input Real table[:, 2] "Signed SI deflection and resisting load";
  input Integer activePoints = size(table, 1) "Number of calibrated rows";
  output Real stiffness "Mean adjacent neutral slopes; sole adjacent slope at a table endpoint";

protected
  Real checked[size(table, 1), 2] "Validated curve";
  Integer sides "Number of adjacent neutral segments";

algorithm
  checked := bearingTable(table, activePoints);
  stiffness := 0;
  sides := 0;
  for i in 1:activePoints loop

    if checked[i, 1] == 0 then
      if i > 1 then
        stiffness := stiffness + (checked[i, 2] - checked[i - 1, 2])/(checked[i, 1] - checked[i - 1, 1]);
        sides := sides + 1;
      end if;

      if i < activePoints then
        stiffness := stiffness + (checked[i + 1, 2] - checked[i, 2])/(checked[i + 1, 1] - checked[i, 1]);
        sides := sides + 1;
      end if;
    end if;
  end for;
  stiffness := stiffness/sides;
  annotation(Inline = false);
end bearingCenterStiffness;
