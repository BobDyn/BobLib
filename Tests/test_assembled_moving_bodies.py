"""Independent spatial Newton-Euler oracle for the native moving-base assembly."""

import ctypes
import shutil
import subprocess
from pathlib import Path

import numpy as np
import pytest


@pytest.fixture(scope="module")
def kernel(tmp_path_factory):
    compiler = shutil.which("cc")
    if compiler is None:
        pytest.skip("C compiler required")
    root = Path(__file__).resolve().parents[1]
    directory = tmp_path_factory.mktemp("moving_bodies")
    (directory/"probe.c").write_text('''#include "BobLibMovingBodies.h"
void assemble(int bodies,int local,const double *mass,const double *inertia,
 const double *rotation,const double *offset,const double *linear,const double *angular,
 const double *omega,const double *linearBias,const double *angularBias,
 const double *force,const double *moment,double *matrix,double *bias) {
 BobLib_assembleMovingBodies(bodies,local,mass,inertia,rotation,offset,linear,
  angular,omega,linearBias,angularBias,force,moment,matrix,bias);
}
void derivative(int bodies,int local,const double *mass,const double *inertia,
 const double *rotation,const double *offset,const double *linear,const double *angular,
 const double *omega,const double *linearBias,const double *angularBias,
 const double *force,const double *moment,
 const double *dmass,const double *dinertia,const double *drotation,const double *doffset,
 const double *dlinear,const double *dangular,const double *domega,
 const double *dlinearBias,const double *dangularBias,const double *dforce,
 const double *dmoment,double *matrix,double *bias) {
 BobLib_assembleMovingBodies_der(bodies,local,mass,inertia,rotation,offset,linear,
  angular,omega,linearBias,angularBias,force,moment,dmass,dinertia,drotation,doffset,
  dlinear,dangular,domega,dlinearBias,dangularBias,dforce,dmoment,matrix,bias);
}
''')
    subprocess.run([compiler, "-std=c11", "-O3", "-Wall", "-Wextra", "-Werror",
                    "-shared", "-fPIC", "-I"+str(root/"BobLib/Resources/Include"),
                    str(directory/"probe.c"), "-o", str(directory/"probe.so")], check=True)
    library = ctypes.CDLL(str(directory/"probe.so"))
    pointer = np.ctypeslib.ndpointer(dtype=np.float64, flags="C_CONTIGUOUS")
    library.assemble.argtypes = [ctypes.c_int, ctypes.c_int] + [pointer]*13
    library.assemble.restype = None
    library.derivative.argtypes = [ctypes.c_int, ctypes.c_int] + [pointer]*24
    library.derivative.restype = None
    library.assemble.derivative = library.derivative
    return library.assemble


@pytest.mark.parametrize("bodies,local", [(1,0),(1,1),(4,2),(5,6)])
def test_spatial_projection_and_power(kernel, bodies, local):
    rng = np.random.default_rng(720+bodies+local)
    for _trial in range(8):
        mass = rng.uniform(0.1,20,bodies)
        raw = rng.normal(size=(bodies,3,3))
        inertia = raw @ np.transpose(raw,(0,2,1))
        rotation = np.asarray([np.linalg.qr(rng.normal(size=(3,3)))[0] for _ in mass])
        if bodies > 1:
            mass[2] = 0
            inertia[2] = 0  # externally owned upright contributes no inertia
        offset = rng.normal(size=(bodies,3))
        linear = rng.normal(size=(bodies,3,local))
        angular = rng.normal(size=(bodies,3,local))
        if _trial % 2:
            # Bodies in a branched mechanism have no velocity contribution
            # from other branches. Exercise exact-zero projection columns.
            linear[:, :, ::2] = 0
            angular[:, :, ::2] = 0
        omega,linear_bias,angular_bias,force,moment = [rng.normal(size=(bodies,3)) for _ in range(5)]
        inputs = [np.ascontiguousarray(x) for x in (mass,inertia,rotation,offset,linear,
                  angular,omega,linear_bias,angular_bias,force,moment)]
        matrix = np.empty((6+local,6+local))
        bias = np.empty(6+local)
        kernel(bodies,local,*inputs,matrix,bias)
        acceleration = rng.normal(size=6+local)
        virtual_speed = rng.normal(size=6+local)
        expected_matrix = np.zeros_like(matrix)
        expected_load = np.zeros_like(bias)
        physical_power = 0
        for i in range(bodies):
            # Construct each spatial map from basis-vector cross products,
            # independently of the native column assembly.
            jv = np.column_stack((np.eye(3), np.cross(np.eye(3),offset[i]).T, linear[i]))
            jw = np.column_stack((np.zeros((3,3)), np.eye(3), angular[i]))
            tensor = rotation[i] @ inertia[i] @ rotation[i].T
            body_force = mass[i]*(jv @ acceleration+linear_bias[i])-force[i]
            body_moment = tensor @ (jw @ acceleration+angular_bias[i]) + np.cross(omega[i],tensor @ omega[i])-moment[i]
            expected_load += jv.T @ body_force + jw.T @ body_moment
            expected_matrix += mass[i]*jv.T @ jv + jw.T @ tensor @ jw
            physical_power += (jv @ virtual_speed) @ body_force + (jw @ virtual_speed) @ body_moment
        np.testing.assert_allclose(matrix,expected_matrix,rtol=2e-13,atol=2e-12)
        np.testing.assert_allclose(matrix,matrix.T,rtol=2e-13,atol=2e-12)
        np.testing.assert_allclose(matrix @ acceleration+bias,expected_load,rtol=2e-13,atol=2e-12)
        assert virtual_speed @ (matrix @ acceleration+bias) == pytest.approx(physical_power,rel=2e-13,abs=2e-12)
        assert virtual_speed @ matrix @ virtual_speed >= -1e-12


@pytest.mark.parametrize("bodies,local", [(1,0),(1,1),(4,2),(5,6)])
def test_assembly_directional_derivative(kernel, bodies, local):
    rng = np.random.default_rng(1850+bodies+local)
    shapes = [(bodies,), (bodies,3,3), (bodies,3,3), (bodies,3),
              (bodies,3,local), (bodies,3,local)] + [(bodies,3)]*5
    for _ in range(4):
        inputs = [rng.normal(size=shape) for shape in shapes]
        # Check each input separately as well as a coupled direction. Arbitrary
        # matrix entries exercise the complete polynomial derivative contract.
        for active in [None, *range(len(shapes))]:
            directions = [rng.normal(size=shape) if active is None or active == i
                          else np.zeros(shape) for i, shape in enumerate(shapes)]
            dm = np.empty((6+local,6+local))
            db = np.empty(6+local)
            kernel.derivative(bodies,local,*inputs,*directions,dm,db)
            for step in (1e-4, 1e-5, 1e-6):
                values = []
                for sign in (-1,1):
                    matrix, bias = np.empty_like(dm), np.empty_like(db)
                    shifted = [x+sign*step*d for x,d in zip(inputs,directions,strict=True)]
                    kernel(bodies,local,*shifted,matrix,bias)
                    values.append((matrix,bias))
                np.testing.assert_allclose(dm,(values[1][0]-values[0][0])/(2*step),rtol=2e-6,atol=3e-6)
                np.testing.assert_allclose(db,(values[1][1]-values[0][1])/(2*step),rtol=2e-6,atol=3e-6)


def test_modelica_assembly_derivative_interface(tmp_path):
    omc = shutil.which("omc")
    if omc is None:
        pytest.skip("OpenModelica required")
    root = Path(__file__).resolve().parents[1]
    (tmp_path/"Probe.mo").write_text('''model Probe
  function evaluate
    input Real t;
    output Real values[2];
  protected
    Real M[6,6];
    Real b[6];
  algorithm
    (M,b):=BobLib.Utilities.Mechanics.Functions.assembleMovingBodies(
      {2+t}, {identity(3)}, {identity(3)}, {{0,0,0}},
      zeros(1,3,0), zeros(1,3,0), zeros(1,3),
      {{t*t,0,0}}, zeros(1,3), {{3*t,0,0}}, zeros(1,3));
    values:={M[1,1],b[1]};
  end evaluate;
  Real values[2]=evaluate(time);
  Real rates[2]=der(values);
equation
  assert(abs(rates[1]-1)<1e-10,"Mass derivative mismatch");
  assert(abs(rates[2]-(4*time+3*time*time-3))<1e-10,"Bias derivative mismatch");
end Probe;
''')
    (tmp_path/"run.mos").write_text(f'''loadModel(Modelica,{{"4.1.0"}});
loadModel(VehicleInterfaces,{{"2.0.2"}});
loadFile("{root}/BobLib/package.mo");
loadFile("Probe.mo");
simulate(Probe,stopTime=1,numberOfIntervals=20);
getErrorString();
''')
    result = subprocess.run([omc,"run.mos"],cwd=tmp_path,capture_output=True,
                            text=True,timeout=90,check=True)
    log = result.stdout+result.stderr
    assert "Error:" not in log and "LOG_ASSERT" not in log, log[-10000:]
    assert "The simulation finished successfully" in log, log
