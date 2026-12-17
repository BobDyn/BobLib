within;
package PortActuation "Experimental Modelica condensation of massless suspension actuation"

  function rotate

    input Real n[3];
    input Real phi;
    input Real r[3];
    output Real v[3];

  algorithm
    v := cos(phi)*r + sin(phi)*cross(n, r) + (1-cos(phi))*n*(n*r);
    annotation(Inline = true);
  end rotate;

  function closure

    input Real pivot[3];
    input Real axis[3];
    input Real pickup[3];
    input Real target[3];
    input Real length;
    output Real phi;

  protected
    Real n[3];
    Real r[3];
    Real v[3];
    Real d[3];
    Real a;
    Real b;
    Real c;
    Real angle;
    Real plus;
    Real minus;

  algorithm
    n := axis/sqrt(axis*axis);
    r := pickup-pivot;
    v := r-n*(n*r);
    d := pivot+n*(n*r)-target;
    a := 2*d*v;
    b := 2*d*cross(n, v);
    c := length^2-d*d-v*v;
    assert(a*a+b*b>1e-20 and abs(c)<sqrt(a*a+b*b),
      "Actuation mapping reached a singular or infeasible linkage configuration");
    angle := acos(c/sqrt(a*a+b*b));
    plus := atan2(sin(atan2(b, a)+angle), cos(atan2(b, a)+angle));
    minus := atan2(sin(atan2(b, a)-angle), cos(atan2(b, a)-angle));
    phi := if abs(plus)<abs(minus) then plus else minus;
  end closure;

  function geometry

    input BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.DoubleWishbone.WishboneUprightLoopRecord pGeometry;
    input BobLib.Records.VehicleRecord.Chassis.Suspension.AxleDW_BC_StabarRecord pActuation;
    input BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.Stabar.StabarRecord pStabar;
    input Real q;
    input Integer kind = 3 "Direct, bellcrank, or bellcrank with stabilizer";
    output Real y[2] "Spring length and physical left bar-arm angle";

  protected
    Real n[3];
    Real nb[3];
    Real pivot[3];
    Real rod[3];
    Real shock[3];
    Real pickup[3];
    Real theta;
    Real lowerBall[3];
    Real upperPivot[3];
    Real upperAxis[3];
    Real upperAngle;

  algorithm
    pivot := (pGeometry.lowerFore_i+pGeometry.lowerAft_i)/2;
    n := pGeometry.lowerFore_i-pGeometry.lowerAft_i;
    n := n/sqrt(n*n);

    if pActuation.rodToLower then
      rod := pivot+rotate(n, q, pActuation.rodMount-pivot);
    else
      lowerBall := pivot+rotate(n, q, pGeometry.lower_o-pivot);
      upperPivot := (pGeometry.upperFore_i+pGeometry.upperAft_i)/2;
      upperAxis := pGeometry.upperFore_i-pGeometry.upperAft_i;
      upperAxis := upperAxis/sqrt(upperAxis*upperAxis);
      upperAngle := closure(upperPivot, upperAxis, pGeometry.upper_o, lowerBall,
        Modelica.Math.Vectors.length(pGeometry.upper_o-pGeometry.lower_o));
      rod := upperPivot+rotate(upperAxis, upperAngle, pActuation.rodMount-upperPivot);
    end if;

    if kind==1 then
      y[1] := Modelica.Math.Vectors.length(rod-pActuation.shockMount);
      y[2] := 0;
    else
    nb := pActuation.bellcrankPivotAxis;
    nb := nb/sqrt(nb*nb);
    theta := closure(pActuation.bellcrankPivot, nb, pActuation.bellcrankRodPickup,
      rod, Modelica.Math.Vectors.length(pActuation.bellcrankRodPickup-pActuation.rodMount));
    shock := pActuation.bellcrankPivot+rotate(nb, theta,
      pActuation.bellcrankShockPickup-pActuation.bellcrankPivot);
    pickup := pActuation.bellcrankPivot+rotate(nb, theta,
      pActuation.bellcrankStabarPickup-pActuation.bellcrankPivot);
    y[1] := Modelica.Math.Vectors.length(shock-pActuation.shockMount);
    y[2] := if kind==3 then closure(pStabar.leftBarEnd, {0, 1, 0}, pStabar.leftArmEnd,
      pickup, Modelica.Math.Vectors.length(pActuation.bellcrankStabarPickup-pStabar.leftArmEnd)) else 0;
    end if;
  end geometry;

  function fit

    input BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.DoubleWishbone.WishboneUprightLoopRecord pGeometry;
    input BobLib.Records.VehicleRecord.Chassis.Suspension.AxleDW_BC_StabarRecord pActuation;
    input BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.Stabar.StabarRecord pStabar;
    input Real lower;
    input Real upper;
    input Integer segments;
    input Integer kind = 3 "Actuation architecture";
    output Real coefficients[segments, 2, 6];

  protected
    Real vandermonde[6, 6];
    Real samples[6, 2];
    Real x;
    Real q;

  algorithm
    for segment in 1:segments loop
      for i in 1:6 loop
        x := -cos(Modelica.Constants.pi*(i-1)/5);
        q := lower+(upper-lower)*(segment-0.5+0.5*x)/segments;
        samples[i, :] := geometry(pGeometry, pActuation, pStabar, q, kind);
        for j in 1:6 loop
          vandermonde[i, j] := x^(j-1);
        end for;
      end for;
      for k in 1:2 loop
        coefficients[segment, k, :] := Modelica.Math.Matrices.solve(vandermonde, samples[:, k]);
      end for;
    end for;
  end fit;

  function evaluate

    input Real coefficients[:, :, 6];
    input Real lower;
    input Real upper;
    input Real q;
    input Integer quantity;
    input Integer derivativeOrder = 0;
    output Real value;

  protected
    Integer segment;
    Real x;
    Real scale;
    Real slope;

  algorithm
    assert(q>=lower and q<=upper, "Suspension coordinate outside fitted actuation envelope");
    scale := 2*size(coefficients, 1)/(upper-lower);
    segment := min(size(coefficients, 1), max(1, integer((q-lower)*scale/2)+1));
    x := (q-lower)*scale-2*segment+1;
    value := coefficients[segment, quantity, 6];
    slope := 0;
    for j in 5:-1:1 loop
      slope := slope*x+value;
      value := value*x+coefficients[segment, quantity, j];
    end for;

    if derivativeOrder==1 then
      value := slope*scale;
    end if;
  end evaluate;

  partial model PartialActuation "Tabular forces projected through fitted massless linkage geometry"

    replaceable record AxleRecord = BobLib.Records.VehicleRecord.Chassis.Suspension.DoubleWishboneBellcrankStabarRecord constrainedby BobLib.Records.VehicleRecord.Chassis.Suspension.AxleRecord;
    parameter AxleRecord pAxle "Axle geometry and force calibration";
    parameter BobLib.Records.VehicleRecord.Chassis.Suspension.AxleDW_BC_StabarRecord normalized "Common actuation geometry for fitting";
    parameter Integer kind "Actuation architecture, direct one, bellcrank two, stabilizer three";
    parameter Real lower = -0.14 "Lower bound of left-equivalent suspension coordinate in radians";
    parameter Real upper = 0.18 "Upper bound of left-equivalent suspension coordinate in radians";
    parameter Integer segments = 64 "Number of local quintic intervals";
    parameter Boolean quasiStatic = false "Disable damping for equilibrium studies" annotation(choices(checkBox = true));
    parameter Real coefficients[segments, 2, 6] = fit(
      pAxle.geometry, normalized, pAxle.stabilizer,
      lower,
      upper,
      segments, kind) "Polynomial coefficients generated from this axle calibration, or fitted at initialization";
    Modelica.Mechanics.Rotational.Interfaces.Flange_a left annotation(Placement(transformation(origin = {-100, 0}, extent = {{-10, -10}, {10, 10}})));
    Modelica.Mechanics.Rotational.Interfaces.Flange_a right annotation(Placement(transformation(origin = {100, 0}, extent = {{-10, -10}, {10, 10}})));
    Real leftValues[2];
    Real rightValues[2];
    Real leftSlope[2];
    Real rightSlope[2];
    Real leftVelocity;
    Real rightVelocity;
    Real leftForce;
    Real rightForce;
    Real twist;

  equation
    for i in 1:2 loop
      leftValues[i] = evaluate(coefficients, lower, upper, left.phi, i, 0);
      rightValues[i] = evaluate(coefficients, lower, upper, -right.phi, i, 0);
      leftSlope[i] = evaluate(coefficients, lower, upper, left.phi, i, 1);
      rightSlope[i] = evaluate(coefficients, lower, upper, -right.phi, i, 1);
    end for;
    leftVelocity = leftSlope[1]*der(left.phi);
    rightVelocity = -rightSlope[1]*der(right.phi);
    leftForce = BobLib.Utilities.Math.interpolateFixed(
      pAxle.actuation.springTable[1:pAxle.actuation.springPoints, 1],
      pAxle.actuation.springTable[1:pAxle.actuation.springPoints, 2],
      pAxle.actuation.springFreeLength-leftValues[1])
      +(if quasiStatic then 0 else BobLib.Utilities.Math.interpolateFixed(pAxle.actuation.damperTable[1:pAxle.actuation.damperPoints, 1], pAxle.actuation.damperTable[1:pAxle.actuation.damperPoints, 2], -leftVelocity));
    rightForce = BobLib.Utilities.Math.interpolateFixed(
      pAxle.actuation.springTable[1:pAxle.actuation.springPoints, 1],
      pAxle.actuation.springTable[1:pAxle.actuation.springPoints, 2],
      pAxle.actuation.springFreeLength-rightValues[1])
      +(if quasiStatic then 0 else BobLib.Utilities.Math.interpolateFixed(pAxle.actuation.damperTable[1:pAxle.actuation.damperPoints, 1], pAxle.actuation.damperTable[1:pAxle.actuation.damperPoints, 2], -rightVelocity));
    twist = leftValues[2]-rightValues[2];
    left.tau = -leftForce*leftSlope[1]+pAxle.stabilizer.barRate*twist*leftSlope[2];
    right.tau = rightForce*rightSlope[1]+pAxle.stabilizer.barRate*twist*rightSlope[2];
    annotation(Icon(graphics = {Rectangle(extent = {{-80, 40}, {80, -40}}, lineColor = {0, 0, 0}), Text(extent = {{-90, 80}, {90, 50}}, textString = "%name")}), Diagram(coordinateSystem(extent = {{-100, -100}, {100, 100}})));
  end PartialActuation;

  model Direct

    extends PartialActuation(redeclare record AxleRecord = BobLib.Records.VehicleRecord.Chassis.Suspension.DoubleWishboneDirectRecord, final kind = 1,
      normalized(rodToLower = pAxle.actuation.rodToLower,
        rodMount = pAxle.actuation.rodMount,
        shockMount = pAxle.actuation.shockMount,
        springPoints = pAxle.actuation.springPoints,
        springTable = pAxle.actuation.springTable,
        springFreeLength = pAxle.actuation.springFreeLength,
        damperPoints = pAxle.actuation.damperPoints,
        damperTable = pAxle.actuation.damperTable,
        bellcrankPivot = zeros(3),
        bellcrankPivotAxis = {1, 0, 0},
        bellcrankRodPickup = zeros(3),
        bellcrankShockPickup = zeros(3),
        bellcrankStabarPickup = zeros(3),
        rodPickup = 1,
        shockPickup = 2,
        stabarPickup = 3));
  end Direct;
  model Bellcrank

    extends PartialActuation(redeclare record AxleRecord = BobLib.Records.VehicleRecord.Chassis.Suspension.DoubleWishboneBellcrankRecord, final kind = 2,
      normalized(rodToLower = pAxle.actuation.rodToLower,
        rodMount = pAxle.actuation.rodMount,
        shockMount = pAxle.actuation.shockMount,
        springPoints = pAxle.actuation.springPoints,
        springTable = pAxle.actuation.springTable,
        springFreeLength = pAxle.actuation.springFreeLength,
        damperPoints = pAxle.actuation.damperPoints,
        damperTable = pAxle.actuation.damperTable,
        bellcrankPivot = pAxle.actuation.bellcrankPivot,
        bellcrankPivotAxis = pAxle.actuation.bellcrankPivotAxis,
        bellcrankRodPickup = pAxle.actuation.bellcrankRodPickup,
        bellcrankShockPickup = pAxle.actuation.bellcrankShockPickup,
        bellcrankStabarPickup = zeros(3),
        rodPickup = 1,
        shockPickup = 2,
        stabarPickup = 3));
  end Bellcrank;
  model Stabilizer

    extends PartialActuation(redeclare record AxleRecord = BobLib.Records.VehicleRecord.Chassis.Suspension.DoubleWishboneBellcrankStabarRecord, final kind = 3,
      normalized = pAxle.actuation);
  end Stabilizer;
end PortActuation;
