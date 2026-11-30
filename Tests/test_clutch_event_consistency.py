"""Regress torque-dependent clutch events under the sparse nonlinear solver."""
import shutil
import subprocess

import pytest
from test_brake_placement import LOAD, run_model


@pytest.mark.parametrize("inertia", [0.0002, 0.02, 2.0])
@pytest.mark.parametrize("direction", [-1, 1])
def test_sparse_solver_relocks_without_chattering(tmp_path, inertia, direction):
    """Solve the sticking branch across four decades of rotational inertia."""
    if shutil.which("omc") is None:
        pytest.skip("OpenModelica is not installed")
    fixture = tmp_path / "Relock.mo"
    fixture.write_text(f'''model Relock
  extends BobLibTest.Drivelines.Internal.TestConstantFrictionClutch(
    inertia={inertia}, direction={direction});
end Relock;
''')
    script = tmp_path / "build.mos"
    script.write_text(LOAD + f'''loadFile("{fixture.as_posix()}");
setCommandLineOptions("-d=NLSanalyticJacobian --tearingStrictness=veryStrict");
buildModel(Relock,stopTime=0.4,tolerance=1e-8,outputFormat="csv");
getErrorString();
''')
    built = subprocess.run(["omc", str(script)], cwd=tmp_path, capture_output=True,
                           text=True, timeout=90, check=True)
    assert "Error:" not in built.stdout, built.stdout
    executable = tmp_path / ("Relock.exe" if (tmp_path / "Relock.exe").exists() else "Relock")
    result = subprocess.run([str(executable), "-nls=kinsol", "-lv=LOG_STATS"],
                            cwd=tmp_path, capture_output=True, text=True, timeout=15)
    (tmp_path / "simulation.log").write_text(result.stdout + result.stderr)
    assert result.returncode == 0, result.stdout + result.stderr
    assert "simulation finished successfully" in result.stdout
    assert "Chattering detected" not in result.stdout


@pytest.mark.parametrize("direction", [-1, 1])
@pytest.mark.parametrize("smooth", [False, True])
def test_standard_clutch_trajectory_and_breakaway(tmp_path, direction, smooth):
    """Retain the standard static/sliding law through breakaway and relocking."""
    fixture = tmp_path / "Reference.mo"
    source = '''model Reference
  Modelica.Mechanics.Rotational.Components.Clutch reference(fn_max=1,cgeo=1,mu_pos=[0,0.85],peak=1/0.85);
  BobLib.Drivelines.Internal.ConstantFrictionClutch candidate(fn_max=1,cgeo=1,slidingFrictionRatio=0.85,peak=1/0.85);
  Modelica.Mechanics.Rotational.Components.Inertia ra(J=1,w(start=10,fixed=true),phi(start=0,fixed=true)), rb(J=1,w(start=10,fixed=false));
  Modelica.Mechanics.Rotational.Components.Inertia ca(J=1,w(start=10,fixed=true),phi(start=0,fixed=true)), cb(J=1,w(start=10,fixed=false));
  Modelica.Mechanics.Rotational.Sources.Torque rta,rtb,cta,ctb;
  Real applied;
equation
  connect(ra.flange_b,reference.flange_a); connect(rb.flange_a,reference.flange_b);
  connect(ca.flange_b,candidate.flange_a); connect(cb.flange_a,candidate.flange_b);
  connect(rta.flange,ra.flange_a); connect(rtb.flange,rb.flange_b);
  connect(cta.flange,ca.flange_a); connect(ctb.flange,cb.flange_b);
  applied=if time<0.1 then 10 else if time<0.3 then 80 else 10;
  rta.tau=applied; cta.tau=applied; rtb.tau=-applied; ctb.tau=-applied;
  reference.f_normalized=if time<0.7 then 50 else 0;
  candidate.f_normalized=reference.f_normalized;
  assert(noEvent(abs(ra.w-ca.w)<1e-6 and abs(rb.w-cb.w)<1e-6),"Clutch trajectory differs from standard MSL law");
  assert(noEvent(abs(ca.w+cb.w-20)<1e-6),"Angular momentum not conserved");
  assert(noEvent(candidate.lossPower>=-1e-6),"Clutch generates energy");
  assert(time<0.6 or time>=0.7 or candidate.locked,"Clutch did not relock");
end Reference;
'''
    load = ("if time<0.1 then 10 else if time<0.2 then 10+700*(time-0.1) "
            "else if time<0.3 then 80-700*(time-0.2) else 10") if smooth else (
                "if time<0.1 then 10 else if time<0.3 then 80 else 10")
    source = source.replace(
        "applied=if time<0.1 then 10 else if time<0.3 then 80 else 10;",
        f"applied={direction}*({load});")
    fixture.write_text(source)
    run_model(tmp_path, f'loadFile("{fixture.as_posix()}"); simulate(Reference,stopTime=0.8,tolerance=1e-9);')
