"""Keep bellcrank and stabilizer-bar loops on the branch chosen at initialization (issue #91).

A push/pullrod-bellcrank loop and a drop-link-bar loop each have two
assemblies. When OpenModelica solved them as nonlinear systems, a failed
solve in an FMU step could converge on the other assembly, and the car stayed
there: at rest, 0.69 deg nose up with both rear springs 16 mm short. The loops
are now closed in closed form (MSL JointUSR/JointSSR), with the branch chosen
once at initialization. These tests pin both halves of that fix.
"""
import json
import math
import re
import shutil
import subprocess
from pathlib import Path

import pytest

from modelica_initialization_checks import OMC_COMMAND_LINE_OPTIONS

ROOT = Path(__file__).resolve().parents[1]
# TestRrAxleDW uses DoubleWishboneBellcrankStabar (Bellcrank3 and Stabar).
# TestBellcrank2 covers the bellcrank of DoubleWishboneBellcrank.
FIXTURES = ('BobLibTest.Chassis.Suspension.TestRrAxleDW',
            'BobLibTest.Chassis.Suspension.Components.TestBellcrank2')
LOOP_VARIABLE = re.compile(r'(^|\.)(left|right)?(b|B)ellcrank\.|(^|\.)stabar\.')
# Second solution of the fixture loop: 1 - cos(theta) + 2 sin(theta) = 0.
OTHER_BRANCH_RAD = -2*math.atan(2)


def run_omc(tmp_path: Path, body: str, extra_files: tuple[Path, ...] = ()) -> str:
    if shutil.which('omc') is None:
        pytest.skip('OpenModelica omc is not installed')
    loads = ''.join(f'loadFile("{path}");\n' for path in extra_files)
    script = tmp_path / 'run.mos'
    script.write_text(f'''setCommandLineOptions("{OMC_COMMAND_LINE_OPTIONS}");
loadModel(Modelica, {{"4.1.0"}});
loadModel(VehicleInterfaces, {{"2.0.2"}});
loadFile("{ROOT}/BobLib/package.mo");
loadFile("{ROOT}/Tests/BobLibTest/package.mo");
{loads}cd("{tmp_path}");
{body}
getErrorString();
''')
    result = subprocess.run(['omc', str(script)], cwd=tmp_path, capture_output=True,
                            text=True, timeout=900, check=True)
    (tmp_path / 'omc.log').write_text(result.stdout + result.stderr)
    return result.stdout


def nonlinear_unknowns(info: Path) -> list[str]:
    equations = json.loads(info.read_text())['equations']
    return [name for equation in equations
            if equation.get('tag') == 'tornsystem' and equation.get('display') == 'non-linear'
            for name in equation.get('defines', [])]


@pytest.mark.parametrize('fixture', FIXTURES)
def test_bellcrank_and_stabar_loops_have_no_nonlinear_solve(fixture, tmp_path):
    output = run_omc(tmp_path, f'translateModel({fixture}, fileNamePrefix="m");')
    info = tmp_path / 'm_info.json'
    assert info.exists(), output
    unknowns = nonlinear_unknowns(info)
    # The jounce fixture still solves its wishbone loops; that proves the parser sees systems.
    if fixture.endswith('TestRrAxleDW'):
        assert any('WishboneUprightLoop' in name for name in unknowns), unknowns
    loop_unknowns = [name for name in unknowns if LOOP_VARIABLE.search(name)]
    assert not loop_unknowns, (
        'A bellcrank or stabilizer-bar angle is solved numerically again, so a failed '
        f'solve can move the linkage to its second assembly: {loop_unknowns}')


def test_bellcrank_holds_the_branch_selected_by_phi_guess(tmp_path):
    other = math.degrees(OTHER_BRANCH_RAD)
    models = tmp_path / 'BranchFixture.mo'
    models.write_text(f'''model BranchFixture
  extends BobLibTest.Chassis.Suspension.Components.TestBellcrank3(
    rodEndSpeed = 2, bellcrank(phi_guess = {other + 5:.6f}));
equation
  assert(max(abs(bellcrank.pickupFrame1.r_0 -
    {{0.1*cos(2*time - {-OTHER_BRANCH_RAD!r}), 0.1*sin(2*time - {-OTHER_BRANCH_RAD!r}), 0}})) < 1e-7,
    "The bellcrank must assemble on the branch nearest phi_guess and stay on it");
end BranchFixture;
''')
    output = run_omc(tmp_path, 'simulate(BranchFixture, stopTime=1, tolerance=1e-8, '
                     'numberOfIntervals=100);', (models,))
    assert 'The simulation finished successfully' in output, output
