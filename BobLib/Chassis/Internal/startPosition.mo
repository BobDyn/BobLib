within BobLib.Chassis.Internal;

function startPosition "Sprung center of mass with the car resting on its tires at design suspension height"

  import Modelica.Units.SI;

  input SI.Position rCM[3] "Design position of the sprung center of mass, chassis coordinates";
  input SI.Mass sprungMass "Sprung mass";
  input SI.Mass frontCornerMass "Suspension and wheel mass of one front corner";
  input SI.Mass rearCornerMass "Suspension and wheel mass of one rear corner";
  input SI.TranslationalSpringConstant frontTireStiffness "Vertical stiffness of one front tire";
  input SI.TranslationalSpringConstant rearTireStiffness "Vertical stiffness of one rear tire";
  output SI.Position r[3] "Start position in world coordinates, road at z = 0";

algorithm

  // OpenModelica drops this check when it inlines the function.
  assert(frontTireStiffness > 0 and rearTireStiffness > 0,
    "The road contact needs a tire with a radial stiffness above zero (tire.wheel.vertical.wheelC)");

  // Design coordinates have unloaded tires that just touch the road.
  r := rCM - {0, 0, Modelica.Constants.g_n*(sprungMass + 2*(frontCornerMass + rearCornerMass))/
    (2*(frontTireStiffness + rearTireStiffness))};
  annotation(Documentation(info = "<html><p>All four tires carry the weight in parallel. The car then starts within its small static pitch of equilibrium instead of falling onto its tires. A calibration whose springs do not hold the design height still settles from here.</p></html>"));
end startPosition;
