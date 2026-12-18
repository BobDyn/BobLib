"""Keep bellcrank and stabilizer-bar loops on the branch chosen at initialization (issue #91).

A push/pullrod-bellcrank loop and a drop-link-bar loop each have two
assemblies. When OpenModelica solved them as nonlinear systems, a failed
solve in an FMU step could converge on the other assembly, and the car stayed
there: at rest, 0.69 deg nose up with both rear springs 16 mm short. The loops
are now closed in closed form (MSL JointUSR/JointSSR), with the branch chosen
once at initialization. These tests pin both halves of that fix, and that a
rod pulled out of reach stops the run with a bellcrank message.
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


# Driven fixture: the rod end turns about the pivot axis at 2 rad/s and also
# slides along the rod in the turning frame, so it moves relative to the
# bellcrank. Pivot at the origin, axis z, pickup_1 = (0.1, 0, 0) and the rod end
# at (0.1, -0.2 + s, 0) in the turning frame: the rod length is 0.2 m.
DRIVEN_FIXTURE = '''model {name}
  inner Modelica.Mechanics.MultiBody.World world(n = {{0, 0, -1}}, enableAnimation = false);
  inner parameter Boolean headless = true;
  Modelica.Mechanics.MultiBody.Parts.Fixed fixed(r = {{0, 0, 0}}, animation = false);
  Modelica.Mechanics.MultiBody.Joints.Revolute turn(n = {{0, 0, 1}}, useAxisFlange = true,
    animation = false, phi(start = 0, fixed = true));
  Modelica.Mechanics.Rotational.Sources.ConstantSpeed turnSpeed(w_fixed = 2);
  Modelica.Mechanics.MultiBody.Parts.FixedTranslation toRodEnd(r = {{0.1, -0.2, 0}}, animation = false);
  Modelica.Mechanics.MultiBody.Joints.Prismatic slide(n = {{0, 1, 0}}, useAxisFlange = true, animation = false);
  Modelica.Mechanics.Translational.Sources.Position slidePosition(exact = true);
  Modelica.Blocks.Sources.RealExpression s(y = {slide});
  BobLib.Chassis.Suspension.Components.Bellcrank3 bellcrank(
    pivot = {{0, 0, 0}}, pivotAxis = {{0, 0, 1}}, pickup_1 = {{0.1, 0, 0}},
    pickup_2 = {{0.1, 0.1, 0}}, pickup_3 = {{0, 0.1, 0}}, rodMount = {{0.1, -0.2, 0}},
    phi_guess = {phi_guess}, linkDiameter = 0.02, jointDiameter = 0.03);
  Real my = -0.2 + s.y "Rod end y in the turning frame";
  Real R = sqrt(0.01 + my^2) "Rod end distance from the pivot";
  Real theta = 2*time + atan2(my, 0.1) {sign} acos((0.01 + R^2 - 0.04)/(0.2*R))
    "Closed-form angle of pickup_1 on the expected branch";
equation
  connect(fixed.frame_b, turn.frame_a);
  connect(turnSpeed.flange, turn.axis);
  connect(turn.frame_b, toRodEnd.frame_a);
  connect(toRodEnd.frame_b, slide.frame_a);
  connect(s.y, slidePosition.s_ref);
  connect(slidePosition.flange, slide.axis);
  connect(slide.frame_b, bellcrank.rodFrame);
  connect(fixed.frame_b, bellcrank.mountFrame);
  {checks}
end {name};
'''
FOLLOWS_BRANCH = ('assert(max(abs(bellcrank.pickupFrame1.r_0 - {0.1*cos(theta), 0.1*sin(theta), 0})) < 1e-7, '
                  '"The bellcrank must stay on the branch chosen at initialization");')


@pytest.mark.parametrize('branch', ['design', 'other'])
def test_bellcrank_keeps_its_branch_while_the_rod_end_moves(branch, tmp_path):
    # Over 1 s the pair turns 115 deg while the rod end slides 50 mm. The design
    # branch ends near 115 deg and the other near -12 deg, so a solver that took
    # the solution nearest phi_guess at each step would cross branches here.
    phi_guess = 0 if branch == 'design' else round(math.degrees(OTHER_BRANCH_RAD) + 5, 6)
    models = tmp_path / 'Driven.mo'
    models.write_text(DRIVEN_FIXTURE.format(
        name='Driven', slide='0.05*sin(2*time)', phi_guess=phi_guess,
        sign='+' if branch == 'design' else '-', checks=FOLLOWS_BRANCH))
    output = run_omc(tmp_path, 'simulate(Driven, stopTime=1, tolerance=1e-8, '
                     'numberOfIntervals=200);', (models,))
    assert 'The simulation finished successfully' in output, output


def test_rod_out_of_reach_stops_with_a_bellcrank_message(tmp_path):
    # Pulling the rod end 120 mm away along the rod leaves the pickup circle
    # behind after about 0.7 s. The run must stop, not jump to the other branch.
    models = tmp_path / 'OutOfReach.mo'
    models.write_text(DRIVEN_FIXTURE.format(
        name='OutOfReach', slide='-0.12*time', phi_guess=0, sign='+', checks=''))
    output = run_omc(tmp_path, 'simulate(OutOfReach, stopTime=1, tolerance=1e-8, '
                     'numberOfIntervals=200);', (models,))
    assert 'The simulation finished successfully' not in output, output
    assert 'push/pullrod can no longer reach the bellcrank' in output, output
    # The MSL joint may still print its generic loop message; the BobLib one,
    # which names the rod and the hardpoints to check, must come first.
    generic = output.find('Singular position of loop')
    assert generic == -1 or output.index('push/pullrod can no longer reach') < generic, output
