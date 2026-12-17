within BobLib.Chassis.Internal.MinimalCoordinates;

package Geometry "Analytical corner geometry with first and second coordinate derivatives"

  extends Modelica.Icons.FunctionsPackage;

  function product "Product of scalar value/first/second derivative triples"

    input Real a[3];
    input Real b[3];
    output Real c[3];

  algorithm
    c := {a[1]*b[1], a[2]*b[1] + a[1]*b[2], a[3]*b[1] + 2*a[2]*b[2] + a[1]*b[3]};
    annotation(Inline = true);
  end product;

  function reciprocal "Reciprocal with derivatives on a nonsingular branch"

    input Real a[3];
    output Real c[3];

  algorithm
    assert(abs(a[1]) > 1e-14, "Singular corner coordinate mapping");
    c := {1/a[1], -a[2]/a[1]^2, 2*a[2]^2/a[1]^3 - a[3]/a[1]^2};
    annotation(Inline = true);
  end reciprocal;

  function root "Positive square root with derivatives away from tangency"

    input Real a[3];
    output Real c[3];

  algorithm
    assert(a[1] > 1e-14, "Corner branch is unreachable or singular at a tangency");
    c[1] := sqrt(a[1]);
    c[2] := a[2]/(2*c[1]);
    c[3] := a[3]/(2*c[1]) - a[2]^2/(4*c[1]^3);
    annotation(Inline = true);
  end root;

  function fixedVector "Vector with zero coordinate derivatives"

    input Real v[3];
    output Real a[3, 3] "Rows are vector components, columns are value/first/second derivative";

  algorithm
    a[:, 1] := v;
    a[:, 2:3] := zeros(3, 2);
    annotation(Inline = true);
  end fixedVector;

  function dotProduct "Vector dot product with coordinate derivatives"

    input Real a[3, 3];
    input Real b[3, 3];
    output Real c[3];

  algorithm
    c := zeros(3);
    for i in 1:3 loop
      c := c + product(a[i, :], b[i, :]);
    end for;
    annotation(Inline = true);
  end dotProduct;

  function crossProduct "Vector cross product with coordinate derivatives"

    input Real a[3, 3];
    input Real b[3, 3];
    output Real c[3, 3];

  algorithm
    c[:, 1] := cross(a[:, 1], b[:, 1]);
    c[:, 2] := cross(a[:, 2], b[:, 1]) + cross(a[:, 1], b[:, 2]);
    c[:, 3] := cross(a[:, 3], b[:, 1]) + 2*cross(a[:, 2], b[:, 2]) + cross(a[:, 1], b[:, 3]);
    annotation(Inline = true);
  end crossProduct;

  function scale "Scalar-vector product with coordinate derivatives"

    input Real s[3];
    input Real a[3, 3];
    output Real c[3, 3];

  algorithm
    for i in 1:3 loop
      c[i, :] := product(s, a[i, :]);
    end for;
    annotation(Inline = true);
  end scale;

  function unitVector "Normalize a vector and differentiate the normalization"

    input Real a[3, 3];
    output Real c[3, 3];

  algorithm
    c := scale(reciprocal(root(dotProduct(a, a))), a);
    annotation(Inline = true);
  end unitVector;

  function circleSphere "Reference-branch intersection of an oriented circle and sphere"

    input Real center[3, 3];
    input Real e1[3, 3];
    input Real e2[3, 3];
    input Real radius;
    input Real sphereCenter[3, 3];
    input Real length;
    input Real branch "Sign of the reference sphere-center projection onto e2";
    output Real point[3, 3];
    output Real cosine[3];
    output Real sine[3];

  protected
    Real d[3, 3];
    Real a[3];
    Real b[3];
    Real c[3];
    Real den[3];
    Real disc[3];

  algorithm
    assert(radius > 1e-10 and abs(branch) > 0.5, "Degenerate reference corner geometry");
    d := sphereCenter - center;
    a := dotProduct(d, e1);
    b := dotProduct(d, e2);
    c := (dotProduct(d, d) + {radius^2 - length^2, 0, 0})/(2*radius);
    den := product(a, a) + product(b, b);
    disc := root(den - product(c, c));
    cosine := product(product(a, c) + branch*product(b, disc), reciprocal(den));
    sine := product(product(b, c) - branch*product(a, disc), reciprocal(den));
    point := center + radius*(scale(cosine, e1) + scale(sine, e2));
  end circleSphere;

  pure function cornerJetNative "Stack-allocated native evaluation of the analytical geometry jets"

    input Real q[3];
    input Real geometry[8, 3];
    input Real rack[3];
    input Real centers[4, 3];
    input Real tieAxis[3];
    input Real rackDisplacement[3, 3];
    output Real position[4, 3, 3];
    output Real rotation[4, 3, 3, 3];
    output Real wheel[3, 3];
    external "C" BobLib_cornerJet(q, geometry, rack, centers, tieAxis, rackDisplacement, position, rotation, wheel)
      annotation(Include = "#include \"BobLibCornerGeometry.h\"", IncludeDirectory = "modelica://BobLib/Resources/Include");
  end cornerJetNative;

  function cornerJet "Analytical geometry with native stack storage"

    input Real q[3];
    input BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.DoubleWishbone.WishboneUprightLoopRecord pGeometry;
    input Real rack[3];
    input Real centers[4, 3];
    input Real tieAxis[3];
    input Real rackDisplacement[3, 3] = zeros(3, 3);
    output Real position[4, 3, 3];
    output Real rotation[4, 3, 3, 3];
    output Real wheel[3, 3];

  algorithm
(
      position,
      rotation,
      wheel):=cornerJetNative(
        q,
        {pGeometry.lowerFore_i, pGeometry.lowerAft_i, pGeometry.upperFore_i, pGeometry.upperAft_i, pGeometry.lower_o, pGeometry.upper_o, pGeometry.tie_o, pGeometry.wheelCenter},
        rack,
        centers,
        tieAxis,
        rackDisplacement);
  end cornerJet;

  function cornerJetModelica "Four body poses with directional derivatives for suspension and rack motion"

    import Modelica.Math.Vectors;
    input Real q[3] "Lower-arm angle, directional rate and directional acceleration";
    input BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.DoubleWishbone.WishboneUprightLoopRecord pGeometry;
    input Real rack[3] "Fixed inboard tie pickup in reference chassis axes";
    input Real centers[4, 3] "Reference centers of mass: lower arm, upper arm, upright, tie rod";
    input Real tieAxis[3] "First universal-joint axis at the rack";
    input Real rackDisplacement[3, 3] = zeros(
      3,
      3) "Rack translation and its first two directional derivatives in reference chassis axes";
    output Real position[4, 3, 3] "Body CG, with value/first/second derivative in last index";
    output Real rotation[4, 3, 3, 3] "Body-to-chassis rotation and two derivatives in last index";
    output Real wheel[3, 3] "Wheel-center position and two derivatives";

  protected
    Real lowerPivot[3];
    Real upperPivot[3];
    Real nl[3];
    Real nu[3];
    Real kl[3, 3];
    Real ku[3, 3];
    Real rl[3];
    Real ru[3];
    Real circleCenter[3];
    Real e10[3];
    Real e20[3];
    Real d0[3];
    Real t0[3];
    Real basis0[3, 3];
    Real basis[3, 3, 3];
    Real l[3, 3];
    Real upper[3, 3];
    Real axis[3, 3];
    Real e1[3, 3];
    Real e2[3, 3];
    Real tip[3, 3];
    Real center[3, 3];
    Real c[3];
    Real s[3];
    Real radius;
    Real axial;
    Real branch;
    Real origins[4, 3, 3];
    Real offsets[4, 3];
    Real movingRack[3, 3];

  algorithm
    movingRack := fixedVector(rack) + rackDisplacement;
    lowerPivot := (pGeometry.lowerFore_i + pGeometry.lowerAft_i)/2;
    upperPivot := (pGeometry.upperFore_i + pGeometry.upperAft_i)/2;
    nl := Vectors.normalizeWithAssert(pGeometry.lowerFore_i - pGeometry.lowerAft_i);
    nu := Vectors.normalizeWithAssert(pGeometry.upperFore_i - pGeometry.upperAft_i);
    kl := [0, -nl[3], nl[2]; nl[3], 0, -nl[1]; -nl[2], nl[1], 0];
    ku := [0, -nu[3], nu[2]; nu[3], 0, -nu[1]; -nu[2], nu[1], 0];
    rotation[1, :, :, 1] := identity(3) + sin(q[1])*kl + (1 - cos(q[1]))*kl*kl;
    rotation[1, :, :, 2] := (cos(q[1])*kl + sin(q[1])*kl*kl)*q[2];
    rotation[1, :, :, 3] := (-sin(q[1])*kl + cos(q[1])*kl*kl)*q[2]^2 + (cos(q[1])*kl + sin(q[1])*kl*kl)*q[3];
    rl := pGeometry.lower_o - lowerPivot;
    for k in 1:3 loop
      l[:, k] := rotation[1, :, :, k]*rl;
    end for;
    l[:, 1] := l[:, 1] + lowerPivot;

    ru := pGeometry.upper_o - upperPivot;
    circleCenter := upperPivot + nu*(nu*ru);
    radius := Vectors.length(pGeometry.upper_o - circleCenter);
    e10 := (pGeometry.upper_o - circleCenter)/radius;
    e20 := cross(nu, e10);
    branch := sign((pGeometry.lower_o - circleCenter)*e20);
    (upper, c, s) := circleSphere(fixedVector(circleCenter), fixedVector(e10), fixedVector(e20), radius, l,
      Vectors.length(pGeometry.upper_o - pGeometry.lower_o), branch);
    rotation[2, :, :, 1] := identity(3) + s[1]*ku + (1 - c[1])*ku*ku;
    rotation[2, :, :, 2] := s[2]*ku - c[2]*ku*ku;
    rotation[2, :, :, 3] := s[3]*ku - c[3]*ku*ku;

    d0 := Vectors.normalizeWithAssert(pGeometry.upper_o - pGeometry.lower_o);
    t0 := pGeometry.tie_o - pGeometry.lower_o;
    axial := t0*d0;
    radius := Vectors.length(t0 - axial*d0);
    axis := unitVector(upper - l);
    e1 := unitVector(fixedVector(t0) - scale(dotProduct(fixedVector(t0), axis), axis));
    e2 := crossProduct(axis, e1);
    center := l + axial*axis;
    e10 := (t0 - axial*d0)/radius;
    e20 := cross(d0, e10);
    branch := sign((rack - pGeometry.lower_o - axial*d0)*e20);
    (tip, c, s) := circleSphere(center, e1, e2, radius, movingRack,
      Vectors.length(pGeometry.tie_o - rack), branch);
    basis[:, 1, :] := (tip - center)/radius;
    basis[:, 2, :] := crossProduct(axis, basis[:, 1, :]);
    basis[:, 3, :] := axis;
    basis0 := [e10, e20, d0];
    for k in 1:3 loop
      rotation[3, :, :, k] := basis[:, :, k]*transpose(basis0);
    end for;

    basis[:, 1, :] := unitVector(tip - movingRack);
    basis[:, 2, :] := unitVector(crossProduct(fixedVector(tieAxis), basis[:, 1, :]));
    basis[:, 3, :] := crossProduct(basis[:, 1, :], basis[:, 2, :]);
    e10 := Vectors.normalizeWithAssert(pGeometry.tie_o - rack);
    e20 := Vectors.normalizeWithAssert(cross(tieAxis, e10));
    basis0 := [e10, e20, cross(e10, e20)];
    for k in 1:3 loop
      rotation[4, :, :, k] := basis[:, :, k]*transpose(basis0);
    end for;

    origins[1, :, :] := fixedVector(lowerPivot);
    origins[2, :, :] := fixedVector(upperPivot);
    origins[3, :, :] := l;
    origins[4, :, :] := movingRack;
    offsets := centers - {lowerPivot, upperPivot, pGeometry.lower_o, rack};
    for i in 1:4 loop
      for k in 1:3 loop
        position[i, :, k] := origins[i, :, k] + rotation[i, :, :, k]*offsets[i, :];
      end for;
    end for;
    for k in 1:3 loop
      wheel[:, k] := l[:, k] + rotation[3, :, :, k]*(pGeometry.wheelCenter - pGeometry.lower_o);
    end for;
  end cornerJetModelica;

  function corner "Four body poses and exact coordinate derivatives for a fixed rack"

    import Modelica.Math.Vectors;
    input Real q "Lower-arm rotation from the reference geometry, in radians";
    input BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.DoubleWishbone.WishboneUprightLoopRecord pGeometry;
    input Real rack[3] "Fixed inboard tie pickup in reference chassis axes";
    input Real centers[4, 3] "Reference centers of mass: lower arm, upper arm, upright, tie rod";
    input Real tieAxis[3] "First universal-joint axis at the rack";
    output Real position[4, 3, 3] "Body CG, with value/first/second derivative in last index";
    output Real rotation[4, 3, 3, 3] "Body-to-chassis rotation and two derivatives in last index";
    output Real wheel[3, 3] "Wheel-center position and two derivatives";

  algorithm
    (position, rotation, wheel) := cornerJet({q, 1, 0}, pGeometry, rack, centers, tieAxis);
  end corner;

  function poses "Corner poses with analytical time derivatives of order 0"

    input Real q "Lower-arm angle";
    input Real s "Rack displacement along the chassis y axis";
    input BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.DoubleWishbone.WishboneUprightLoopRecord pGeometry;
    input Real rack[3] "Neutral rack pickup";
    input Real centers[4, 3] "Reference CG positions";
    input Real tieAxis[3] "First universal axis";
    output Real position[4, 3];
    output Real rotation[4, 3, 3];
    output Real wheel[3];

  protected
    Real p[4, 3, 3];
    Real r[4, 3, 3, 3];
    Real w[3, 3];

  algorithm
    (p, r, w) := cornerJet({q, 0, 0}, pGeometry, rack, centers, tieAxis,
      {{0, 0, 0}, {s, 0, 0}, {0, 0, 0}});
    position := p[:, :, 1];
    rotation := r[:, :, :, 1];
    wheel := w[:, 1];
    annotation(derivative(noDerivative = pGeometry, noDerivative = rack, noDerivative = centers, noDerivative = tieAxis) = poses_der);
  end poses;

  function poses_der "Corner poses with analytical time derivatives of order 1"

    input Real q "Lower-arm angle";
    input Real s "Rack displacement along the chassis y axis";
    input BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.DoubleWishbone.WishboneUprightLoopRecord pGeometry;
    input Real rack[3] "Neutral rack pickup";
    input Real centers[4, 3] "Reference CG positions";
    input Real tieAxis[3] "First universal axis";
    input Real q_der "Lower-arm angular velocity";
    input Real s_der "Rack translation velocity";
    output Real position[4, 3];
    output Real rotation[4, 3, 3];
    output Real wheel[3];

  protected
    Real p[4, 3, 3];
    Real r[4, 3, 3, 3];
    Real w[3, 3];

  algorithm
    (p, r, w) := cornerJet({q, q_der, 0}, pGeometry, rack, centers, tieAxis,
      {{0, 0, 0}, {s, s_der, 0}, {0, 0, 0}});
    position := p[:, :, 2];
    rotation := r[:, :, :, 2];
    wheel := w[:, 2];
    annotation(derivative(order = 2, noDerivative = pGeometry, noDerivative = rack, noDerivative = centers, noDerivative = tieAxis) = poses_der2);
  end poses_der;

  function poses_der2 "Corner poses with analytical time derivatives of order 2"

    input Real q "Lower-arm angle";
    input Real s "Rack displacement along the chassis y axis";
    input BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.DoubleWishbone.WishboneUprightLoopRecord pGeometry;
    input Real rack[3] "Neutral rack pickup";
    input Real centers[4, 3] "Reference CG positions";
    input Real tieAxis[3] "First universal axis";
    input Real q_der "Lower-arm angular velocity";
    input Real s_der "Rack translation velocity";
    input Real q_der2 "Lower-arm angular acceleration";
    input Real s_der2 "Rack translation acceleration";
    output Real position[4, 3];
    output Real rotation[4, 3, 3];
    output Real wheel[3];

  protected
    Real p[4, 3, 3];
    Real r[4, 3, 3, 3];
    Real w[3, 3];

  algorithm
    (p, r, w) := cornerJet({q, q_der, q_der2}, pGeometry, rack, centers, tieAxis,
      {{0, 0, 0}, {s, s_der, s_der2}, {0, 0, 0}});
    position := p[:, :, 3];
    rotation := r[:, :, :, 3];
    wheel := w[:, 3];
  end poses_der2;

  pure function kinematics "Packed body poses for compiler differentiation"

    input Real q;
    input Real s;
    input BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.DoubleWishbone.WishboneUprightLoopRecord pGeometry;
    input Real rack[3];
    input Real centers[4, 3];
    input Real tieAxis[3];
    output Real value[4, 12];

    external "C" BobLib_cornerPackedFields(
      q,
      s,
      0,
      0,
      pGeometry.lowerFore_i,
      pGeometry.lowerAft_i,
      pGeometry.upperFore_i,
      pGeometry.upperAft_i,
      pGeometry.lower_o,
      pGeometry.upper_o,
      pGeometry.tie_o,
      pGeometry.wheelCenter,
      rack,
      centers,
      tieAxis,
      0,
      value)
      annotation(Include = "#include \"BobLibCornerGeometry.h\"", IncludeDirectory = "modelica://BobLib/Resources/Include");
    annotation(derivative(noDerivative = pGeometry, noDerivative = rack, noDerivative = centers, noDerivative = tieAxis) = kinematics_der);
  end kinematics;

  class Context "Immutable native geometry calibration"
    extends ExternalObject;
    function constructor

      input BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.DoubleWishbone.WishboneUprightLoopRecord pGeometry;
      input Real rack[3];
      input Real centers[4, 3];
      input Real tieAxis[3];
      output Context context;
      external "C" context = BobLib_cornerContextCreate(
        pGeometry.lowerFore_i, pGeometry.lowerAft_i, pGeometry.upperFore_i, pGeometry.upperAft_i,
        pGeometry.lower_o, pGeometry.upper_o, pGeometry.tie_o, pGeometry.wheelCenter, rack, centers, tieAxis)
        annotation(Include = "#include \"BobLibCornerGeometry.h\"", IncludeDirectory = "modelica://BobLib/Resources/Include");
    end constructor;
    function destructor

      input Context context;
      external "C" BobLib_cornerContextDestroy(context) annotation(Include = "#include \"BobLibCornerGeometry.h\"", IncludeDirectory = "modelica://BobLib/Resources/Include");
    end destructor;
  end Context;

  function poseComponent "Scalar pose entry with explicit velocity and acceleration derivatives"

    input Real q;
    input Real s;
    input Context context "Immutable geometry calibration";
    input Integer body "Packed body index, from one through four";
    input Integer component "Packed pose component, from one through twelve";
    output Real value;

  algorithm
    value := kinematicsComponent(q, s, context, 0, 0, 0, body, component);
    annotation(derivative = poseComponent_der);
  end poseComponent;

  function poseComponent_der "Scalar pose velocity linear in coordinate rates"

    input Real q;
    input Real s;
    input Context context "Immutable geometry calibration";
    input Integer body "Packed body index, from one through four";
    input Integer component "Packed pose component, from one through twelve";
    input Real q_der;
    input Real s_der;
    output Real value;

  algorithm
    value := kinematicsComponent(q, s, context, 1, 0, 1, body, component)*q_der
      + kinematicsComponent(q, s, context, 0, 1, 1, body, component)*s_der;
    annotation(InlineAfterIndexReduction = true, derivative(order = 2) = poseComponent_der2);
  end poseComponent_der;

  function poseComponent_der2 "Scalar pose acceleration with explicit linear acceleration terms"

    input Real q;
    input Real s;
    input Context context "Immutable geometry calibration";
    input Integer body "Packed body index, from one through four";
    input Integer component "Packed pose component, from one through twelve";
    input Real q_der;
    input Real s_der;
    input Real q_der2;
    input Real s_der2;
    output Real value;

  algorithm
    value := kinematicsComponent(q, s, context, q_der, s_der, 2, body, component)
      +kinematicsComponent(q, s, context, 1, 0, 1, body, component)*q_der2
      +kinematicsComponent(q, s, context, 0, 1, 1, body, component)*s_der2;
    annotation(InlineAfterIndexReduction = true);
  end poseComponent_der2;

  pure function kinematicsComponent "Scalar geometry entry using immutable native calibration"
    input Real q;
    input Real s;
    input Context context "Immutable geometry calibration";
    input Real q_der;
    input Real s_der;
    input Integer order "Derivative order, from zero through two";
    input Integer body "Packed body index, from one through four";
    input Integer component "Packed pose component, from one through twelve";
    output Real value;
    external "C" value = BobLib_cornerContextComponent(context, q, s, q_der, s_der, order, body, component)
      annotation(Include = "#include \"BobLibCornerGeometry.h\"", IncludeDirectory = "modelica://BobLib/Resources/Include");
    annotation(derivative = kinematicsComponent_der);
  end kinematicsComponent;

  function kinematicsComponent_der "Scalar geometry derivative with analytical rate terms"

    input Real q;
    input Real s;
    input Context context "Immutable geometry calibration";
    input Real q_der;
    input Real s_der;
    input Integer order "Derivative order, from zero through two";
    input Integer body "Packed body index, from one through four";
    input Integer component "Packed pose component, from one through twelve";
    input Real q_dot;
    input Real s_dot;
    input Real q_der_dot;
    input Real s_der_dot;
    output Real value;

  protected
    Real h;

  algorithm
    value := 0;

    if q_dot<>0 or s_dot<>0 or q_der_dot<>0 or s_der_dot<>0 then
      if order==0 then
        value := kinematicsComponent(q, s, context, q_dot, s_dot, 1, body, component);
      elseif order==1 then
        value := (kinematicsComponent(q, s, context, q_der+q_dot, s_der+s_dot, 2, body, component)
          -kinematicsComponent(q, s, context, q_der-q_dot, s_der-s_dot, 2, body, component))/4
          +kinematicsComponent(q, s, context, q_der_dot, s_der_dot, 1, body, component);
      else

        if q_dot<>0 or s_dot<>0 then
          h := 1e-5/max(1, max(abs(q_dot), 100*abs(s_dot)));
          value := (kinematicsComponent(q+h*q_dot, s+h*s_dot, context, q_der, s_der, 2, body, component)
            -kinematicsComponent(q-h*q_dot, s-h*s_dot, context, q_der, s_der, 2, body, component))/(2*h);
        end if;

        if q_der_dot<>0 or s_der_dot<>0 then
          value := value+(kinematicsComponent(q, s, context, q_der+q_der_dot, s_der+s_der_dot, 2, body, component)
            -kinematicsComponent(q, s, context, q_der-q_der_dot, s_der-s_der_dot, 2, body, component))/2;
        end if;
      end if;
    end if;
  end kinematicsComponent_der;

  function kinematics_der "Pose velocity linear in coordinate rates"

    input Real q;
    input Real s;
    input BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.DoubleWishbone.WishboneUprightLoopRecord pGeometry;
    input Real rack[3];
    input Real centers[4, 3];
    input Real tieAxis[3];
    input Real q_der;
    input Real s_der;
    output Real value[4, 12];

  algorithm
    value:=kinematicsDirection(
      q,
      s,
      pGeometry,
      rack,
      centers,
      tieAxis,
      1,
      0)*q_der+kinematicsDirection(q, s, pGeometry, rack, centers, tieAxis, 0, 1)*s_der;
    annotation(InlineAfterIndexReduction = true, derivative(order = 2, noDerivative = pGeometry, noDerivative = rack, noDerivative = centers, noDerivative = tieAxis) = kinematics_der2);
  end kinematics_der;

  function kinematics_der2 "Pose acceleration with explicit linear coordinate-acceleration terms"

    input Real q;
    input Real s;
    input BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.DoubleWishbone.WishboneUprightLoopRecord pGeometry;
    input Real rack[3];
    input Real centers[4, 3];
    input Real tieAxis[3];
    input Real q_der;
    input Real s_der;
    input Real q_der2;
    input Real s_der2;
    output Real value[4, 12];

  algorithm
    value:=kinematicsBias(
      q,
      s,
      pGeometry,
      rack,
      centers,
      tieAxis,
      q_der,
      s_der)+kinematicsDirection(
        q,
        s,
        pGeometry,
        rack,
        centers,
        tieAxis,
        1,
        0)*q_der2+kinematicsDirection(q, s, pGeometry, rack, centers, tieAxis, 0, 1)*s_der2;
    annotation(InlineAfterIndexReduction = true);
  end kinematics_der2;

  pure function kinematicsDirection "Directional pose derivative for a supplied coordinate direction"

    input Real q;
    input Real s;
    input BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.DoubleWishbone.WishboneUprightLoopRecord pGeometry;
    input Real rack[3];
    input Real centers[4, 3];
    input Real tieAxis[3];
    input Real q_der;
    input Real s_der;
    output Real value[4, 12];

    external "C" BobLib_cornerPackedFields(
      q,
      s,
      q_der,
      s_der,
      pGeometry.lowerFore_i,
      pGeometry.lowerAft_i,
      pGeometry.upperFore_i,
      pGeometry.upperAft_i,
      pGeometry.lower_o,
      pGeometry.upper_o,
      pGeometry.tie_o,
      pGeometry.wheelCenter,
      rack,
      centers,
      tieAxis,
      1,
      value)
      annotation(Include = "#include \"BobLibCornerGeometry.h\"", IncludeDirectory = "modelica://BobLib/Resources/Include");
    annotation(derivative(noDerivative = pGeometry, noDerivative = rack, noDerivative = centers, noDerivative = tieAxis) = kinematicsDirection_der);
  end kinematicsDirection;

  pure function kinematicsBias "Pose acceleration at zero coordinate acceleration"

    input Real q;
    input Real s;
    input BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.DoubleWishbone.WishboneUprightLoopRecord pGeometry;
    input Real rack[3];
    input Real centers[4, 3];
    input Real tieAxis[3];
    input Real q_der;
    input Real s_der;
    output Real value[4, 12];

    external "C" BobLib_cornerPackedFields(
      q,
      s,
      q_der,
      s_der,
      pGeometry.lowerFore_i,
      pGeometry.lowerAft_i,
      pGeometry.upperFore_i,
      pGeometry.upperAft_i,
      pGeometry.lower_o,
      pGeometry.upper_o,
      pGeometry.tie_o,
      pGeometry.wheelCenter,
      rack,
      centers,
      tieAxis,
      2,
      value)
      annotation(Include = "#include \"BobLibCornerGeometry.h\"", IncludeDirectory = "modelica://BobLib/Resources/Include");
    annotation(derivative(noDerivative = pGeometry, noDerivative = rack, noDerivative = centers, noDerivative = tieAxis) = kinematicsBias_der);
  end kinematicsBias;

  function kinematicsDirection_der "Analytical directional derivative of the pose Jacobian product"

    input Real q;
    input Real s;
    input BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.DoubleWishbone.WishboneUprightLoopRecord pGeometry;
    input Real rack[3];
    input Real centers[4, 3];
    input Real tieAxis[3];
    input Real q_der;
    input Real s_der;
    input Real q_dot;
    input Real s_dot;
    input Real q_der_dot;
    input Real s_der_dot;
    output Real value[4, 12];

  algorithm
    if q_dot==0 and s_dot==0 and q_der_dot==0 and s_der_dot==0 then
      value:=zeros(4, 12);
    else
      value:=(kinematicsBias(q, s, pGeometry, rack, centers, tieAxis, q_der+q_dot, s_der+s_dot)-kinematicsBias(q, s, pGeometry, rack, centers, tieAxis, q_der-q_dot, s_der-s_dot))/4+kinematicsDirection(q, s, pGeometry, rack, centers, tieAxis, q_der_dot, s_der_dot);
    end if;
  end kinematicsDirection_der;

  function kinematicsBias_der "Solver Jacobian of acceleration bias, with analytical rate terms"

    input Real q;
    input Real s;
    input BobLib.Records.VehicleRecord.Chassis.Suspension.Templates.DoubleWishbone.WishboneUprightLoopRecord pGeometry;
    input Real rack[3];
    input Real centers[4, 3];
    input Real tieAxis[3];
    input Real q_der;
    input Real s_der;
    input Real q_dot;
    input Real s_dot;
    input Real q_der_dot;
    input Real s_der_dot;
    output Real value[4, 12];

  protected
    Real h;

  algorithm
    value:=zeros(4, 12);

    if q_dot<>0 or s_dot<>0 then
      h:=1e-5/max(1, max(abs(q_dot), 100*abs(s_dot)));
      value:=(kinematicsBias(q+h*q_dot, s+h*s_dot, pGeometry, rack, centers, tieAxis, q_der, s_der)-kinematicsBias(q-h*q_dot, s-h*s_dot, pGeometry, rack, centers, tieAxis, q_der, s_der))/(2*h);
    end if;

    if q_der_dot<>0 or s_der_dot<>0 then
      value:=value+(kinematicsBias(q, s, pGeometry, rack, centers, tieAxis, q_der+q_der_dot, s_der+s_der_dot)-kinematicsBias(q, s, pGeometry, rack, centers, tieAxis, q_der-q_der_dot, s_der-s_der_dot))/2;
    end if;
    annotation(Documentation(info = "<html><p>Coordinate derivatives of the acceleration bias are third geometry derivatives. This handler uses a centered numerical difference only for that solver-Jacobian contribution. Pose, velocity, acceleration and projected dynamics retain analytical first and second derivatives. Rate derivatives use exact Hessian polarization. Zero seeds return exact zero without evaluating geometry.</p></html>"));
  end kinematicsBias_der;

  annotation(Icon(graphics = {Rectangle(extent = {{-100, 100}, {100, -100}}, lineColor = {0, 0, 0}, fillPattern = FillPattern.None)}));
end Geometry;
