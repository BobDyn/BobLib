"""The LiteDirect clutch sticks at zero slip only within its static capacity."""

import ctypes
import json
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

SRC = Path(__file__).resolve().parents[1] / "development/prototypes"
STUB = """
#include <math.h>
#include <string.h>
enum { NX = 2, CLUTCH_STATE = 1, TORQUE_INDEX = 0, STATIC_INDEX = 1 };
static int mode, cache_valid;
static double drive, capacity, torque;
/* While stuck, the clutch carries the whole drive torque. */
static int evaluate(double t, const double *x, double *rate) {
  if (x[CLUTCH_STATE] != 0 || mode != 0) return 1;
  torque = drive + 0*t;
  rate[0] = rate[1] = 0;
  return 0;
}
static double bob_read(int index, int part) { return index == TORQUE_INDEX ? torque : capacity + 0*part; }
#include "lite_clutch.h"
int settle(double d, double c, int before, double *x) {
  drive = d; capacity = c; torque = 0; mode = before; cache_valid = 1;
  return settle_clutch(0, x) ? 99 : mode;
}
"""


@pytest.fixture(scope="module")
def settle(tmp_path_factory):
    compiler = shutil.which("cc")
    if compiler is None:
        pytest.skip("C compiler required")
    folder = tmp_path_factory.mktemp("clutch")
    (folder / "stub.c").write_text(STUB)
    library = folder / "stub.so"
    subprocess.run(
        [compiler, "-std=c11", "-Wall", "-Werror", "-shared", "-fPIC", f"-I{SRC}",
         str(folder / "stub.c"), "-lm", "-o", str(library)],
        check=True,
    )
    native = ctypes.CDLL(str(library)).settle
    native.argtypes = [ctypes.c_double, ctypes.c_double, ctypes.c_int,
                       ctypes.POINTER(ctypes.c_double)]

    def call(drive, capacity, before):
        x = (ctypes.c_double * 2)(5.0, 1e-9)
        return native(drive, capacity, before, x), list(x)

    return call


@pytest.mark.parametrize(
    ("drive", "expected"),
    [(39.0, 0), (-39.0, 0), (40.0, 0), (40.03, 0), (40.05, 1), (41.0, 1), (-41.0, -1), (-90.0, -1), (0.0, 0)],
)
@pytest.mark.parametrize("before", [1, -1])
def test_clutch_at_zero_slip(settle, drive, expected, before):
    # A slip reversal at 90 N m against 40 N m of capacity must slide on, not lock.
    assert settle(drive, 40.0, before) == (expected, [5.0, 0.0])


# A flywheel behind a clutch: x0 is the slip, u0 the holding torque and u1 the
# capacity, both in 100 N m. x1 is a shaft that never turns back and x2 decays.
PLANT = """
#include <cvode/cvode.h>
#include <cvode/cvode_ls.h>
#include <nvector/nvector_serial.h>
#include <sunlinsol/sunlinsol_dense.h>
#include <sunmatrix/sunmatrix_dense.h>
#include <stdint.h>
/* OpenModelica ships SUNDIALS 5.4, the driver uses the names of SUNDIALS 7. */
#if SUNDIALS_VERSION_MAJOR < 6
typedef realtype sunrealtype;
typedef void *SUNContext;
#define SUN_COMM_NULL 0
#define SUNContext_Create(comm, context) (*(context) = 0, 0)
#define N_VNew_Serial(n, context) N_VNew_Serial(n)
#define CVodeCreate(method, context) CVodeCreate(method)
#define SUNDenseMatrix(m, n, context) SUNDenseMatrix(m, n)
#define SUNLinSol_Dense(y, a, context) SUNLinSol_Dense(y, a)
#define CVodeSetJacEvalFrequency(memory, n) CVodeSetMaxStepsBetweenJac(memory, n)
#define CVodeClearStopTime(memory) CVodeSetStopTime(memory, 1e30)
#endif
#include "DRIVER"
static double torque, capacity;
static int flip_in, flipped;
int bob_direct_rhs_mode(double t, const double *x, const double *s, const double *u, int m,
                        double *rate, double *z, int *iterations) {
  double hold = 100*u[0] + (flipped ? 80 : 0);
  capacity = 100*u[1];
  torque = m ? m*capacity : hold;
  rate[0] = m ? 2*(hold - torque) : 0;
  rate[1] = 0;
  rate[2] = -x[2] + flipped;
  z[0] = torque;
  return 0;
}
int bob_res(double t, const double *x, const double *dx, const double *z, const double *u,
            double *r) { return 0; }
double bob_read(int index, int part) {
  return part ? 1 : index == TORQUE_INDEX ? torque : index == STATIC_INDEX ? capacity : 1;
}
uint64_t bob_mode_signature(void) { return flipped; }
int bob_update_mode(double *x) {
  memcpy(x, N_VGetArrayPointer(values), NX*sizeof(double));
  if (flip_in && --flip_in == 0) flipped = 1;
  return 0;
}
int drive(int steps, const double *commands, int flip, double *slip, int *state) {
  double x[NX] = {slip[0], 100, 1}, dx[NX], z[NZ] = {0};
  int k, status;
  flip_in = flip;
  if (lite_init() || (status = lite_prepare(0, x, dx, z, commands))) return -999;
  for (k = 0; k < steps; k++) {
    status = lite_step(k/120., 1/120., x, dx, z, commands + 6*k, commands + 6*k + 3);
    if (status) return status;
    slip[k] = x[0];
    state[k] = mode;
  }
  return 0;
}
"""
CONFIG = """
enum { NX = 3, NZ = 1, NR = 4, NU = 3, CLUTCH_STATE = 0, TORQUE_INDEX = 0, STATIC_INDEX = 1,
       MOTOR_STATE = 1, MOTOR_DIRECTION = 2, VCU_DIRECTION = 3, MOTOR_EPS = 0, VCU_EPS = 1,
       VCU_SPEED_SIGN = 2 };
#define LOCALIZE_SHAFT 1
#define DIRECT_NATIVE_OBSERVATIONS 1
#define CVODE_RESTART_STEP_CAP 0
#define CVODE_JACOBIAN_FREQUENCY 500
#define CVODE_ROOT_SLICE 0
#define CVODE_FAST_SLIDING_ROOTS 1
#define CVODE_PROFILE 0
#define CVODE_REUSE_EVALUATIONS 1
#define CVODE_TOLERANCE 3e-8
#define CVODE_COMMAND_JACOBIAN 0
"""
OMC_INCLUDE = Path("/usr/include/omc/sundials")
OMC_LIBRARY_DIRS = (Path("/usr/lib/x86_64-linux-gnu/omc"), Path("/usr/lib/omc"))


@pytest.fixture(scope="module")
def driver(tmp_path_factory):
    compiler = shutil.which("clang") or shutil.which("cc")
    libraries = next((folder for folder in OMC_LIBRARY_DIRS
                      if any((folder / f"libsundials_cvode.{ext}").is_file() for ext in ("so", "a"))), None)
    if compiler is None or libraries is None:
        pytest.skip("OpenModelica's SUNDIALS is required")
    folder = tmp_path_factory.mktemp("driver")
    (folder / "plant.c").write_text(PLANT.replace("DRIVER", str(SRC / "lite_direct_cvode.c")))
    (folder / "stepper_config.h").write_text(CONFIG)
    library = folder / "plant.so"
    names = ("cvode", "nvecserial", "sunmatrixdense", "sunlinsoldense")
    subprocess.run(
        [compiler, "-shared", "-fPIC", "-w", f"-I{folder}", f"-I{OMC_INCLUDE}", f"-I{SRC}",
         str(folder / "plant.c"), f"-L{libraries}", f"-Wl,-rpath,{libraries}",
         *(f"-lsundials_{name}" for name in names), "-lm", "-o", str(library)],
        check=True,
    )

    def call(commands, slip=0.0, flip=0):
        # A process of its own, because the driver keeps its state in globals.
        code = f"""
import ctypes, json
library = ctypes.CDLL({str(library)!r})
commands = {[value for step in commands for torque, limit in step for value in (torque / 100, limit / 100, 0.0)]!r}
steps = len(commands) // 6
slip, state = (ctypes.c_double * steps)({slip!r}), (ctypes.c_int * steps)()
status = library.drive(steps, (ctypes.c_double * len(commands))(*commands), {flip}, slip, state)
print(json.dumps([status, list(slip), list(state)]))
"""
        result = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=True)
        status, slips, states = json.loads(result.stdout)
        assert status == 0
        return slips, states

    return call


def held(torque, capacity=40.0):
    return ((torque, capacity), (torque, capacity))


def test_driver_keeps_a_clutch_locked_within_its_capacity(driver):
    slips, states = driver([held(30), held(-39), ((-39, 40), (39, 40))])
    assert states == [0, 0, 0] and slips == [0, 0, 0]


def test_driver_slides_on_through_zero_slip(driver):
    # The slip falls through zero in step 1 at -90 N m. 2/(kg m2) * (90 - 40) N m * t.
    slips, states = driver([held(-90)] * 3, slip=0.5)
    assert states == [-1, -1, -1]
    assert slips[2] - slips[1] == pytest.approx(-100 / 120, rel=1e-6)


@pytest.mark.parametrize(
    ("commands", "flip"),
    [
        ([held(10), held(90), held(90)], 0),
        ([held(90)] * 3, 0),
        ([held(10)] * 4, 1),
        ([held(40), ((40, 40), (80, 40)), held(80)], 0),
        ([((0, 40), (40, 40)), ((40, 40), (80, 40)), held(80)], 0),
    ],
    ids=["command jump", "first step", "discrete change", "exactly at capacity",
         "ramp to capacity"],
)
def test_driver_releases_a_clutch_above_its_capacity(driver, commands, flip):
    slips, states = driver(commands, flip=flip)
    assert states[-1] == 1 and slips[-1] > 0.1, (slips, states)


@pytest.mark.parametrize("sign", [1, -1])
@pytest.mark.parametrize("before", [[], [held(0, 0)]], ids=["first step", "at rest"])
def test_driver_releases_a_clutch_without_capacity_inside_the_ramp(driver, before, sign):
    # 2/(kg m2) * 25 N m on average for one step, then 2/(kg m2) * 50 N m.
    torque = sign * 50
    slips, states = driver([*before, ((0, 0), (torque, 0)), held(torque, 0)])
    assert states[-2:] == [sign, sign]
    assert slips[-2:] == pytest.approx([sign * 50 / 120, sign * 150 / 120], rel=1e-6)


def test_driver_keeps_a_clutch_without_capacity_or_torque_at_rest(driver):
    slips, states = driver([held(0, 0)] * 3)
    assert states == [0, 0, 0] and slips == [0, 0, 0]


@pytest.mark.parametrize("before", [held(90), held(-90), ((0, 40), (41, 40))])
@pytest.mark.parametrize("after", [0.0, 30.0, -30.0])
def test_driver_locks_a_stopped_clutch_when_the_torque_drops(driver, before, after):
    # Step 1 ends with the clutch at or near zero slip and above its capacity.
    # Friction must stop the clutch. It must never drive the slip.
    slips, states = driver([before, *[held(after)] * 8])
    assert states[-1] == 0 and slips[-1] == 0, (slips, states)
    assert max(map(abs, slips)) <= abs(slips[0]) + 1e-9


@pytest.mark.parametrize("end", [-90.0, -30.0, 0.0, 30.0, 39.0])
@pytest.mark.parametrize("start", [40.001, 40.03, 40.05, 41.0])
def test_driver_does_not_chatter_just_above_the_capacity(driver, start, end):
    slips, states = driver([((0, 40), (40, 40)), ((start, 40), (end, 40)), held(end), held(end)])
    assert states[-1] == (-1 if end == -90 else 0), (slips, states)


def test_driver_releases_at_the_start_of_the_step(driver):
    slips, states = driver([held(90)])
    assert states == [1] and slips[0] == pytest.approx(100 / 120, rel=1e-6)


def test_driver_releases_a_clutch_that_starts_almost_stopped(driver):
    slips, states = driver([held(90)] * 2, slip=5e-10)
    assert states == [1, 1] and slips[0] == pytest.approx(100 / 120, rel=1e-6)


def test_driver_handles_an_event_at_the_end_of_a_step(driver):
    # 260 rad/s^2 of deceleration stops the clutch exactly at the end of step 1.
    slips, states = driver([held(-90)] * 3, slip=260 / 120)
    assert states[-1] == -1
    assert slips == pytest.approx([0, -100 / 120, -200 / 120], abs=1e-6)
