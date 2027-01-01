"""The runtime that BobLib's co-simulation FMUs share.

OpenModelica 1.27.1 writes a source FMU with its own solver runtime. This module
corrects that runtime and makes the sources buildable on any machine. Both
exporters use it: ``Tests/modelica_fmu_export.py`` for a model of your own and
``Tools/export_fmu.py`` for BobLib's vehicle catalog.
"""
from __future__ import annotations

import hashlib
import math
import re
import shutil
from dataclasses import dataclass
from pathlib import Path

# Most state events one communication step may handle; one more fails the step.
# An ordinary step raises a few at most (VehicleFMI: up to 4 in stress runs);
# OpenModelica's simulation runtime warns about chattering from 100 in a row.
CHATTERING_STATE_EVENTS = 100
# CVODE rebuilds its Jacobian when Newton's iteration fails to converge, and
# otherwise at least every 51 steps (its default). OpenModelica 1.27.1's FMU
# runtime builds that Jacobian by finite differences, one model evaluation per
# state. The error test, not the Jacobian, sets the accuracy, so an older
# Jacobian can cost only Newton iterations. In lhre's FMU real-time test, the
# 51-step limit caused nearly all rebuilds, about 40% of all model evaluations,
# and 500 steps kept the Newton iterations per step the same.
CVODE_JACOBIAN_STEPS = 500
# A torn linear system (OpenModelica's method 1) of two or more unknowns first
# tries the LU factors of its last fresh solve, starting from its last
# solution. Each pass corrects the unknowns by the old factors applied to the
# true residual, so the result solves the current system. Accept a correction
# of at most LINEAR_REFINE_TOLERANCE times the largest unknown, about what the
# fresh solve's rounding leaves. A pass that does not halve the correction, or
# more than LINEAR_REFINE_PASSES of them, falls back to the fresh solve, which
# also renews the factors. A system of one unknown gains nothing: its Jacobian
# is one column, which costs about one pass.
LINEAR_REFINE_PASSES = 8
LINEAR_REFINE_TOLERANCE = 1e-12
LINEAR_REFINE = r"""/* BobLib export: solve a torn linear system with the LU factors of its last
 * fresh solve (see LINEAR_REFINE in BobLib's Tools/fmu_runtime.py). Returns 1
 * with x solved, or 0 with x as it was. */
static int boblibRefineLapack(DATA_LAPACK* solverData, LINEAR_SYSTEM_DATA* systemData,
                              RESIDUAL_USERDATA* resUserData, int sysNumber)
{
  int n = (int) systemData->size, i, k, iflag = 1;
  char trans = 'N';
  double last = 0;
  memcpy(solverData->boblibStart, solverData->x->data, n * sizeof(double));
  memcpy(solverData->x->data, solverData->boblibLast, n * sizeof(double));
  for (k = 0; k < PASSES; k++)
  {
    double step = 0, size = 0;
    wrapper_fvec_lapack(solverData->x, solverData->b, &iflag, resUserData, sysNumber);
    dgetrs_(&trans, &n, &solverData->nrhs, solverData->A->data, &n, solverData->ipiv,
            solverData->b->data, &n, &solverData->info);
    if (solverData->info != 0)
      break;
    for (i = 0; i < n; i++)
    {
      solverData->x->data[i] += solverData->b->data[i];
      step = fmax(step, fabs(solverData->b->data[i]));
      size = fmax(size, fabs(solverData->x->data[i]));
    }
    if (step <= TOLERANCE * size)
      return 1;
    /* Also stops on NaN. */
    if (k > 0 && !(step <= 0.5 * last))
      break;
    last = step;
  }
  memcpy(solverData->x->data, solverData->boblibStart, n * sizeof(double));
  return 0;
}

"""


# A co-simulation FMU of OpenModelica 1.27.1 declares canInterpolateInputs and
# stores the input derivatives that fmi2SetRealInputDerivatives gives, but sets
# the extrapolated inputs only before and after each call to CVODE. Inside a
# call, CVODE sees the inputs of the start of the call. Apply the derivatives
# in each right-hand side and root function call, as FMI 2.0 requires. The hook
# is set only for a communication step with a nonzero input derivative, so an
# importer that sets no derivatives gets the same FMU as before.
# A derivative lasts for one successful step. OpenModelica keeps it, so an
# importer that ramps an input and then only holds it would see it ramp on.
INPUT_RAMP = r"""
#if defined(WITH_SUNDIALS) && NUMBER_OF_REAL_INPUTS > 0
/* BobLib export: inputs follow their derivatives inside a CVODE call (see
 * INPUT_RAMP in BobLib's Tools/fmu_runtime.py). */
static void boblibSetInputs(void *instance, double time)
{
  ModelInstance *comp = (ModelInstance *)instance;
  int k;
  for (k = 0; k < NUMBER_OF_REAL_INPUTS; k++)
    setReal(comp, comp->boblib_input_vr[k], comp->boblib_input_start[k]
            + comp->input_real_derivative[k] * (time - comp->boblib_input_time));
}

static void boblibStartInputs(ModelInstance *comp, const fmi2Real *start, fmi2Real time,
                              fmi2Real step)
{
  CVODE_SOLVER *cvodeData;
  int k, ramp = 0, jump = 0;
  if (comp->solverInfo->solverMethod != S_CVODE || !comp->solverInfo->solverData)
    return;
  for (k = 0; k < NUMBER_OF_REAL_INPUTS; k++)
  {
    /* The solver drops its history when an input jumps. */
    jump |= fabs(start[k] - comp->boblib_input_end[k]) > @INPUT_JUMP@ * fmax(1.0, fabs(start[k]));
    comp->boblib_input_start[k] = start[k];
    comp->boblib_input_end[k] = start[k] + comp->input_real_derivative[k] * step;
    ramp |= comp->input_real_derivative[k] != 0;
  }
  comp->boblib_input_time = time;
  cvodeData = (CVODE_SOLVER *)comp->solverInfo->solverData;
  cvodeData->boblibInstance = comp;
  cvodeData->boblibSetInputs = ramp ? boblibSetInputs : NULL;
  if (jump)
    comp->solverInfo->didEventStep = 1;
}

static void boblibStopInputs(ModelInstance *comp)
{
  CVODE_SOLVER *cvodeData;
  if (comp->solverInfo->solverMethod != S_CVODE || !comp->solverInfo->solverData)
    return;
  cvodeData = (CVODE_SOLVER *)comp->solverInfo->solverData;
  /* After an error, the last call may leave the inputs anywhere on the ramp.
   * Set them at the FMU's time, as the runtime does after each CVODE call. */
  if (cvodeData->boblibSetInputs)
    cvodeData->boblibSetInputs(comp, comp->fmuData->localData[0]->timeValue);
  cvodeData->boblibSetInputs = NULL;
}
#endif

"""
INPUT_RAMP_HOOK = (
    "  if (cvodeData->boblibSetInputs)\n"
    "    cvodeData->boblibSetInputs(cvodeData->boblibInstance, time);\n"
)

# An importer that holds each command over a communication step makes the inputs
# jump between steps. CVODE's history then describes another right-hand side.
# CVODE finds out by failing its error test again and again, and what it accepts
# is less accurate. Restart it instead, like after an event. An input counts as
# jumped when it starts a step away from where the last step left it by more than
# INPUT_JUMP, relative to its size, but at least to 1. An input that ramps from
# step to step does not jump.
INPUT_JUMP = 1e-9


@dataclass(frozen=True)
class SourceEdit:
    path: str
    old: str
    new: str


def solver_edits() -> tuple[SourceEdit, ...]:
    """Edits that keep CVODE going and its Jacobian in use."""
    cvode = "simulation/solver/cvode_solver.c"
    return (
        # Roots below the integration accuracy chatter at a held brake or motor
        # direction threshold. Keep hysteresis at the requested tolerance,
        # scaled by each relation's nominal values in Modelica's runtime.
        SourceEdit(
            "simulation/solver/model_help.c",
            "tolZC = TOL_HYSTERESIS_ZEROCROSSINGS * fmax(relativeTol, MINIMAL_STEP_SIZE);",
            "tolZC = fmax(relativeTol, MINIMAL_STEP_SIZE);",
        ),
        # A failed model evaluation inside a CVODE step returns -1, which CVODE
        # treats as unrecoverable; 1 makes it retry with a smaller step, as
        # OpenModelica master does since
        # https://github.com/OpenModelica/OpenModelica/pull/16988 (not in
        # 1.27.1). Without this, driving off after holding the brake at
        # standstill ends the co-simulation.
        SourceEdit(
            cvode,
            "  if (!success)\n  {\n    retVal = -1;\n  }\n",
            "  if (!success)\n  {\n    retVal = 1;\n  }\n",
        ),
        # Keep CVODE's Jacobian for up to CVODE_JACOBIAN_STEPS steps, see there.
        SourceEdit(
            cvode,
            '  checkReturnFlag_SUNDIALS(flag, SUNDIALS_CVLS_FLAG, "CVodeSetLinearSolver");\n',
            '  checkReturnFlag_SUNDIALS(flag, SUNDIALS_CVLS_FLAG, "CVodeSetLinearSolver");\n'
            f"  flag = CVodeSetJacEvalFrequency(cvodeData->cvode_mem, {CVODE_JACOBIAN_STEPS});\n"
            '  checkReturnFlag_SUNDIALS(flag, SUNDIALS_CVLS_FLAG, "CVodeSetJacEvalFrequency");\n',
        ),
    )


# Several instances of one FMU can live in one process, and a host can hold values
# of its own under pthread keys. OpenModelica 1.27.1 keeps the thread data of the
# running instance under one key. It reads that key before it creates it, so in
# Python it takes a value of Python for the thread data of a calling OpenModelica,
# and puts it back in the middle of fmi2DoStep. An error in a C function, such as
# a suspension corner that cannot close, then jumps through that value and kills
# the process. In other hosts the key keeps the instance that started last. Set
# the key and the zero-crossing hysteresis, which is one global too, when a call
# enters an instance, and put the key back when the outermost call leaves it. Free
# the shared memory pool with the last instance only.
INSTANCE_CALLS = r"""/* BobLib export: see INSTANCE_CALLS in BobLib's Tools/fmu_runtime.py. */
static int boblibInstances = 0;

static inline void resetThreadData(ModelInstance* comp)
{
#if defined(OM_HAVE_PTHREADS)
  if (--comp->boblib_calls == 0)
    pthread_setspecific(mmc_thread_data_key, comp->threadDataParent);
#endif
}

static inline void setThreadData(ModelInstance* comp)
{
  /* Without a requested tolerance, use the smaller of the model's step size and
   * tolerance, as OpenModelica's simulation runtime does. Without hysteresis,
   * solver noise flips relations such as VehicleFMI's motor direction latch. */
  setZCtol(comp->toleranceDefined && comp->tolerance > 0 ? comp->tolerance
           : fmin(comp->fmuData->simulationInfo->stepSize,
                  comp->fmuData->simulationInfo->tolerance));
#if defined(OM_HAVE_PTHREADS)
  if (comp->boblib_calls++ == 0)
    comp->threadDataParent = (threadData_t*) pthread_getspecific(mmc_thread_data_key);
  pthread_setspecific(mmc_thread_data_key, comp->threadData);
#endif
}
"""


def instance_edits() -> tuple[SourceEdit, ...]:
    """Edits that keep the instances in one process apart, see INSTANCE_CALLS."""
    interface = "fmi-export/fmu2_model_interface.c"
    return (
        SourceEdit(
            "util/omc_init.c",
            "void mmc_init_nogc(void)\n"
            "{\n"
            "#if defined(OM_HAVE_PTHREADS)\n"
            "  pthread_key_create(&mmc_thread_data_key,NULL);\n"
            "#endif\n",
            "#if defined(OM_HAVE_PTHREADS)\n"
            "static void boblibCreateKey(void)\n"
            "{\n"
            "  pthread_key_create(&mmc_thread_data_key,NULL);\n"
            "}\n"
            "#endif\n\n"
            "void mmc_init_nogc(void)\n"
            "{\n"
            "#if defined(OM_HAVE_PTHREADS)\n"
            "  static pthread_once_t once = PTHREAD_ONCE_INIT;\n"
            "  pthread_once(&once, boblibCreateKey);\n"
            "#endif\n",
        ),
        SourceEdit(
            interface,
            "static inline void resetThreadData(ModelInstance* comp)\n"
            "{\n"
            "#if defined(OM_HAVE_PTHREADS)\n"
            "  if (comp->threadDataParent) {\n"
            "    pthread_setspecific(mmc_thread_data_key, comp->threadDataParent);\n"
            "  }\n"
            "#endif\n"
            "}\n\n"
            "static inline void setThreadData(ModelInstance* comp)\n"
            "{\n"
            "#if defined(OM_HAVE_PTHREADS)\n"
            "  if (comp->threadDataParent) {\n"
            "    pthread_setspecific(mmc_thread_data_key, comp->threadData);\n"
            "  }\n"
            "#endif\n"
            "}\n",
            INSTANCE_CALLS,
        ),
        SourceEdit(
            interface,
            "  threadData_t *threadDataParent = (threadData_t*) "
            "pthread_getspecific(mmc_thread_data_key);\n",
            "  threadData_t *threadDataParent = NULL;\n",
        ),
        SourceEdit(
            interface,
            "#if defined(OM_HAVE_PTHREADS)\n"
            "  pthread_setspecific(mmc_thread_data_key, comp->threadData);\n"
            "#endif\n"
            "  omc_assert = omc_assert_fmi;\n",
            "  boblibInstances++;\n"
            "  setThreadData(comp);\n"
            "  omc_assert = omc_assert_fmi;\n",
        ),
        SourceEdit(interface, "  setZCtol(comp->tolerance); /* set zero-crossing tolerance */\n", ""),
        SourceEdit(
            interface,
            "  freeMemory(comp);\n  free_memory_pool();\n",
            "  freeMemory(comp);\n  if (--boblibInstances == 0)\n    free_memory_pool();\n",
        ),
        SourceEdit(
            interface,
            "  /* call external objects destructors */\n  comp->fmuData",
            "  setThreadData(comp);\n  /* call external objects destructors */\n  comp->fmuData",
        ),
        SourceEdit(
            interface,
            "  /* free simuation data */\n",
            "  resetThreadData(comp);\n  /* free simuation data */\n",
        ),
        # After a failed step the states are CVODE's last trial, so a retry gives
        # wrong results without an error. Refuse it until fmi2Reset.
        SourceEdit(
            interface,
            "  return status;\n}\n\nfmi2Status fmi2CancelStep(",
            "  if (status == fmi2Error || status == fmi2Fatal)\n"
            "    comp->state = model_state_cs_step_failed;\n"
            "  return status;\n}\n\nfmi2Status fmi2CancelStep(",
        ),
        SourceEdit(
            "fmi-export/fmu2_model_interface.h",
            "  threadData_t *threadData, *threadDataParent;\n",
            "  threadData_t *threadData, *threadDataParent;\n"
            "  int boblib_calls;  /* depth of the calls into this instance */\n",
        ),
    )


def tolerance_edits() -> tuple[SourceEdit, ...]:
    """Edits that apply the tolerance requested in fmi2SetupExperiment."""
    cvode = "simulation/solver/cvode_solver.c"
    interface = "fmi-export/fmu2_model_interface.c"
    return (
        # Integration at no or a negative tolerance cannot succeed. Say so here.
        SourceEdit(
            interface,
            "  comp->toleranceDefined = toleranceDefined;\n",
            "  if (toleranceDefined && (!(tolerance > 0) || !isfinite(tolerance)))\n"
            "    return fmi2Error;\n"
            "  comp->toleranceDefined = toleranceDefined;\n",
        ),
        # fmi2Instantiate and fmi2Reset set CVODE up with the model's default
        # tolerance before fmi2SetupExperiment is called, so the requested
        # tolerance never reached it. Apply it, scaled by each state's nominal
        # value as cvode_solver_initial does, whenever cvode_solver_fmi_step
        # starts or restarts CVODE. Without a requested one, set the default
        # again too: a nominal value that depends on a parameter was not known
        # yet when fmi2Instantiate read it.
        SourceEdit(
            cvode,
            "  if (solverInfo->didEventStep || !cvodeData->isInitialized)"
            "    // TODO Save if we have had an event\n"
            "  {\n"
            "    cvode_solver_reinit(data, threadData, solverInfo, cvodeData);\n"
            "    cvodeData->isInitialized = TRUE;\n"
            "  }\n",
            "  if (solverInfo->didEventStep || !cvodeData->isInitialized)"
            "    // TODO Save if we have had an event\n"
            "  {\n"
            "    cvode_solver_reinit(data, threadData, solverInfo, cvodeData);\n"
            "    cvodeData->isInitialized = TRUE;\n"
            "    {\n"
            "      const double tolerance = comp->toleranceDefined && comp->tolerance > 0\n"
            "                               ? comp->tolerance : data->simulationInfo->tolerance;\n"
            "      long int i;\n"
            "      for (i = 0; i < cvodeData->N; i++)\n"
            "      {\n"
            "        NV_Ith_S(cvodeData->absoluteTolerance, i) = tolerance * fmax(fabs(\n"
            "          getNominalFromScalarIdx(data->simulationInfo, data->modelData,\n"
            "                                  VAR_KIND_STATE, i)), 1e-32);\n"
            "      }\n"
            "      flag = CVodeSVtolerances(cvodeData->cvode_mem, tolerance,\n"
            "                               cvodeData->absoluteTolerance);\n"
            "      if (flag < 0)\n"
            "      {\n"
            "        FILTERED_LOG(comp, fmi2Fatal, LOG_STATUSFATAL,\n"
            "          \"fmi2DoStep: ##CVODE## CVodeSVtolerances failed with flag %i.\", flag)\n"
            "        return -1;\n"
            "      }\n"
            "    }\n"
            "  }\n",
        ),
    )


# An input set between steps can trigger an event at the start of the next one,
# for example "when u then reinit(x, 0)". OpenModelica handles that event, but
# CVODE goes on from its old history and loses the new state. eventInfo cannot
# tell: the first functions of the event iteration already settle the discrete
# values, so it reports no change. Compare what the event can change instead, with
# its value at the end of the last step: reading a variable between steps can
# already handle the event.
START_EVENT = """/* BobLib export: a hash of the states and of the discrete values that the last
 * event iteration stored (see START_EVENT in BobLib's Tools/fmu_runtime.py). */
static unsigned long long boblibHash(unsigned long long hash, const void *data, size_t size)
{
  const unsigned char *bytes = (const unsigned char *)data;
  size_t k;
  for (k = 0; k < size; k++)
    hash = (hash ^ bytes[k]) * 1099511628211ULL;
  return hash;
}

static unsigned long long boblibEventState(ModelInstance *comp)
{
  const MODEL_DATA *model = comp->fmuData->modelData;
  const SIMULATION_INFO *info = comp->fmuData->simulationInfo;
  unsigned long long hash = 14695981039346656037ULL;
  hash = boblibHash(hash, comp->fmuData->localData[0]->realVars,
                    model->nStates * sizeof(modelica_real));
  hash = boblibHash(hash, info->realVarsPre + model->nVariablesReal - model->nDiscreteReal,
                    model->nDiscreteReal * sizeof(modelica_real));
  hash = boblibHash(hash, info->integerVarsPre, model->nVariablesInteger * sizeof(modelica_integer));
  return boblibHash(hash, info->booleanVarsPre, model->nVariablesBoolean * sizeof(modelica_boolean));
}

"""


# How often CVODE evaluated the model since the FMU started. Unlike a time, it does
# not depend on the machine, so a test can hold the vehicle FMUs to a budget.
SOLVER_WORK = """/* BobLib export: see SOLVER_WORK in BobLib's Tools/fmu_runtime.py. */
FMI2_Export void boblibSolverWork(fmi2Component c, long *equations, long *eventChecks)
{
  const CALL_STATISTICS *calls = &((ModelInstance *)c)->fmuData->simulationInfo->callStatistics;
  *equations = calls->functionODE;
  *eventChecks = calls->functionZeroCrossingsEquations;
}

"""


def event_edits() -> tuple[SourceEdit, ...]:
    """Edits that find state events inside a communication step."""
    cvode = "simulation/solver/cvode_solver.c"
    interface = "fmi-export/fmu2_model_interface.c"
    return (
        # State events were only detected at the end of a communication step,
        # so events such as a reset happened late. Let CVODE find them inside
        # the step (it already does outside FMUs). Its root function must read
        # the states CVODE passes, as the right-hand side function does.
        # Do not test the values of Newton's last iterate instead: in a stiff
        # model they can miss an event, however close that iterate is.
        SourceEdit(
            cvode,
            "  if(omc_flag[FLAG_NO_ROOTFINDING] || isFMI)\n",
            "  if(omc_flag[FLAG_NO_ROOTFINDING])\n",
        ),
        SourceEdit(
            cvode,
            "#endif\n"
            "  /* eval needed equations (exclude from timer) */\n",
            "#endif\n"
            "  {\n"
            "    long int i;\n"
            "    for (i = 0; i < cvodeData->N; i++)\n"
            "    {\n"
            "      data->localData[0]->realVars[i] = NV_Ith_S(y, i);\n"
            "    }\n"
            "  }\n"
            "  /* eval needed equations (exclude from timer) */\n",
        ),
        # When CVODE stops at a root, cvode_solver_fmi_step reports it ...
        SourceEdit(
            cvode,
            "step done to time = %.15g.\", comp->solverInfo->currentTime)\n"
            "  }\n"
            "  else\n",
            "step done to time = %.15g.\", comp->solverInfo->currentTime)\n"
            "  }\n"
            "  else if (flag == CV_ROOT_RETURN)\n"
            "  {\n"
            "    FILTERED_LOG(comp, fmi2OK, LOG_ALL,\n"
            "      \"fmi2DoStep:##CVODE## state event at time = %.15g.\",\n"
            "      solverInfo->currentTime)\n"
            "    return 1;\n"
            "  }\n"
            "  else\n",
        ),
        # ... and fmi2DoStep handles the event there, then integrates on to the
        # end of the communication step. The event flags are reset for each
        # pass through the loop, or one event would repeat in every later pass.
        # A relation can cross its threshold again and again within one step.
        # Without a limit, VehicleFMI once handled 2,725 state events in one
        # 20 ms step, the last ones less than 1e-12 s apart, and then the
        # process aborted inside the OpenModelica runtime. A step with more than
        # CHATTERING_STATE_EVENTS events fails with fmi2Error instead; it does
        # not skip events. VehicleFMI's motor direction latch can chatter like
        # this when the car pulls away again after holding the brake at
        # standstill.
        SourceEdit(
            interface,
            "  int i, zc_event = 0, time_event = 0;\n"
            "  int flag;\n",
            "  int i, zc_event = 0, time_event = 0, state_events = 0;\n"
            "  int flag;\n",
        ),
        SourceEdit(
            interface,
            "  while (status == fmi2OK && comp->fmuData->localData[0]->timeValue < tEnd)\n"
            "  {\n"
            "    /* fprintf(stderr, \"DoStep",
            "  while (status == fmi2OK && comp->fmuData->localData[0]->timeValue < tEnd)\n"
            "  {\n"
            "    zc_event = 0;\n"
            "    time_event = 0;\n"
            "    /* fprintf(stderr, \"DoStep",
        ),
        SourceEdit(
            interface,
            '          FILTERED_LOG(comp, fmi2Fatal, LOG_STATUSFATAL, "fmi2DoStep: CVODE integrator step failed.")\n'
            "          status = fmi2Fatal;\n"
            "          goto doStep_cleanup;\n"
            "        }\n"
            "#else\n",
            '          FILTERED_LOG(comp, fmi2Error, LOG_STATUSERROR, "fmi2DoStep: CVODE integrator step failed.")\n'
            "          status = fmi2Error;  /* fmi2Reset recovers this instance */\n"
            "          goto doStep_cleanup;\n"
            "        }\n"
            "        if (flag == 1)\n"
            "        {\n"
            f"          if (++state_events > {CHATTERING_STATE_EVENTS})\n"
            "          {\n"
            "            FILTERED_LOG(comp, fmi2Error, LOG_STATUSERROR,\n"
            f"              \"fmi2DoStep: more than {CHATTERING_STATE_EVENTS} state events \"\n"
            "              \"in one communication step, the last at time = %.15g.\",\n"
            "              comp->solverInfo->currentTime)\n"
            "            status = fmi2Error;\n"
            "            goto doStep_cleanup;\n"
            "          }\n"
            "          tNext = comp->solverInfo->currentTime;\n"
            "          time_event = 0;\n"
            "          zc_event = 1;\n"
            "        }\n"
            "#else\n",
        ),
        SourceEdit(
            cvode,
            'FILTERED_LOG(comp, fmi2Fatal, LOG_STATUSFATAL, "fmi2DoStep: ##CVODE## %d error',
            'FILTERED_LOG(comp, fmi2Error, LOG_STATUSERROR, "fmi2DoStep: ##CVODE## %d error',
        ),
        # An event can land within rounding of the end of the step. CVODE refuses
        # to integrate over the interval that is left, so do not ask it to.
        SourceEdit(
            cvode,
            "  solverInfo->currentTime = data->localData[0]->timeValue;\n\n"
            "  N_VSetArrayPointer(states, cvodeData->y);\n",
            "  solverInfo->currentTime = data->localData[0]->timeValue;\n\n"
            "  if (fabs(tNext - solverInfo->currentTime) <= 16 * DBL_EPSILON * fmax(1.0, fabs(tNext)))\n"
            "  {\n"
            "    /* The next call must still restart after an event that ended this one. */\n"
            "    if (solverInfo->didEventStep)\n"
            "      cvodeData->isInitialized = FALSE;\n"
            "    return 0;\n"
            "  }\n\n"
            "  N_VSetArrayPointer(states, cvodeData->y);\n",
        ),
        SourceEdit(
            interface,
            "fmi2Status internalEventIteration(fmi2Component c, fmi2EventInfo *eventInfo)\n{\n",
            START_EVENT
            + SOLVER_WORK
            + "fmi2Status internalEventIteration(fmi2Component c, fmi2EventInfo *eventInfo)\n{\n",
        ),
        SourceEdit(
            interface,
            "  status = internalEventIteration(c, &eventInfo);\n"
            "  if (status != fmi2OK) goto doStep_cleanup;\n\n"
            "  /* Integration loop */\n",
            "  {\n"
            "    const unsigned long long before = comp->boblib_have_event_state\n"
            "                                      ? comp->boblib_event_state : boblibEventState(comp);\n"
            "    comp->boblib_have_event_state = 0;\n"
            "    status = internalEventIteration(c, &eventInfo);\n"
            "    if (status != fmi2OK) goto doStep_cleanup;\n"
            "    if (boblibEventState(comp) != before)\n"
            "      comp->solverInfo->didEventStep = 1;\n"
            "  }\n\n"
            "  /* Integration loop */\n",
        ),
        SourceEdit(
            interface,
            "  done = 1;\n\n  /* catch */\n",
            "  comp->boblib_event_state = boblibEventState(comp);\n"
            "  comp->boblib_have_event_state = 1;\n"
            "  done = 1;\n\n  /* catch */\n",
        ),
        SourceEdit(
            interface,
            "  /* Free CS simulator */\n",
            "  comp->boblib_have_event_state = 0;\n  /* Free CS simulator */\n",
        ),
        SourceEdit(
            "fmi-export/fmu2_model_interface.h",
            "  fmi2Real* event_indicators_prev;\n",
            "  fmi2Real* event_indicators_prev;\n"
            "  unsigned long long boblib_event_state;  /* at the end of the last step */\n"
            "  int boblib_have_event_state;\n",
        ),
        SourceEdit(
            cvode, '#include "cvode_solver.h"\n', '#include "cvode_solver.h"\n#include <float.h>\n'
        ),
    )


def input_ramp_edits() -> tuple[SourceEdit, ...]:
    """Edits that apply input derivatives inside CVODE, see INPUT_RAMP."""
    cvode = "simulation/solver/cvode_solver.c"
    interface = "fmi-export/fmu2_model_interface.c"
    return (
        SourceEdit(
            "simulation/solver/cvode_solver.h",
            "  CVODE_USERDATA *simData;\n} CVODE_SOLVER;\n",
            "  CVODE_USERDATA *simData;\n"
            "  void (*boblibSetInputs)(void *instance, double time);\n"
            "  void *boblibInstance;\n"
            "} CVODE_SOLVER;\n",
        ),
        SourceEdit(
            "fmi-export/fmu2_model_interface.h",
            "  fmi2Real* input_real_derivative;\n} ModelInstance;\n",
            "  fmi2Real* input_real_derivative;\n"
            "  fmi2Real* boblib_input_start;\n"
            "  fmi2Real* boblib_input_end;\n"
            "  fmi2ValueReference* boblib_input_vr;\n"
            "  fmi2Real boblib_input_time;\n"
            "} ModelInstance;\n",
        ),
        SourceEdit(
            interface,
            "  comp->input_real_derivative = (fmi2Real*)functions->allocateMemory("
            "NUMBER_OF_REAL_INPUTS, sizeof(fmi2Real));\n",
            "  comp->input_real_derivative = (fmi2Real*)functions->allocateMemory("
            "NUMBER_OF_REAL_INPUTS, sizeof(fmi2Real));\n"
            "  comp->boblib_input_start = (fmi2Real*)functions->allocateMemory("
            "NUMBER_OF_REAL_INPUTS, sizeof(fmi2Real));\n"
            "  comp->boblib_input_end = (fmi2Real*)functions->allocateMemory("
            "NUMBER_OF_REAL_INPUTS, sizeof(fmi2Real));\n"
            "  comp->boblib_input_vr = (fmi2ValueReference*)functions->allocateMemory("
            "NUMBER_OF_REAL_INPUTS, sizeof(fmi2ValueReference));\n",
        ),
        SourceEdit(
            interface,
            "#else\n  comp->input_real_derivative = NULL;\n#endif\n",
            "#else\n  comp->input_real_derivative = NULL;\n"
            "  comp->boblib_input_start = NULL;\n"
            "  comp->boblib_input_end = NULL;\n"
            "  comp->boblib_input_vr = NULL;\n#endif\n",
        ),
        SourceEdit(
            interface,
            "  freeMemory(comp->input_real_derivative); comp->input_real_derivative = NULL;\n",
            "  freeMemory(comp->input_real_derivative); comp->input_real_derivative = NULL;\n"
            "  freeMemory(comp->boblib_input_start); comp->boblib_input_start = NULL;\n"
            "  freeMemory(comp->boblib_input_end); comp->boblib_input_end = NULL;\n"
            "  freeMemory(comp->boblib_input_vr); comp->boblib_input_vr = NULL;\n",
        ),
        # OpenModelica keeps the derivatives over fmi2Reset.
        SourceEdit(
            interface,
            "  /* reset model data with default start data */\n",
            "#if NUMBER_OF_REAL_INPUTS > 0\n"
            "  memset(comp->input_real_derivative, 0, NUMBER_OF_REAL_INPUTS * sizeof(fmi2Real));\n"
            "  memset(comp->boblib_input_end, 0, NUMBER_OF_REAL_INPUTS * sizeof(fmi2Real));\n"
            "#endif\n"
            "  /* reset model data with default start data */\n",
        ),
        SourceEdit(
            interface,
            "\nfmi2Status fmi2DoStep(fmi2Component c, fmi2Real currentCommunicationPoint,"
            " fmi2Real communicationStepSize, fmi2Boolean noSetFMUStatePriorToCurrentPoint)\n",
            INPUT_RAMP.replace("@INPUT_JUMP@", repr(INPUT_JUMP))
            + "fmi2Status fmi2DoStep(fmi2Component c, fmi2Real currentCommunicationPoint,"
            " fmi2Real communicationStepSize, fmi2Boolean noSetFMUStatePriorToCurrentPoint)\n",
        ),
        SourceEdit(
            interface,
            "    if (mappedIndex != -1)\n"
            "      realInputDerivatives[mappedIndex] = getReal(comp, i);\n"
            "  }\n"
            "#endif\n",
            "    if (mappedIndex != -1)\n"
            "    {\n"
            "      realInputDerivatives[mappedIndex] = getReal(comp, i);\n"
            "      comp->boblib_input_vr[mappedIndex] = i;\n"
            "    }\n"
            "  }\n"
            "#endif\n"
            "#if defined(WITH_SUNDIALS) && NUMBER_OF_REAL_INPUTS > 0\n"
            "  boblibStartInputs(comp, realInputDerivatives, t, communicationStepSize);\n"
            "#endif\n",
        ),
        SourceEdit(
            interface,
            "doStep_cleanup:\n",
            "doStep_cleanup:\n"
            "#if defined(WITH_SUNDIALS) && NUMBER_OF_REAL_INPUTS > 0\n"
            "  boblibStopInputs(comp);\n"
            "#endif\n"
            "#if NUMBER_OF_REAL_INPUTS > 0\n"
            "  if (done && status == fmi2OK)\n"
            "    memset(comp->input_real_derivative, 0, NUMBER_OF_REAL_INPUTS * sizeof(fmi2Real));\n"
            "#endif\n",
        ),
        SourceEdit(
            cvode,
            "  /* Set time */\n  data->localData[0]->timeValue = time;\n",
            "  /* Set time */\n  data->localData[0]->timeValue = time;\n" + INPUT_RAMP_HOOK,
        ),
        SourceEdit(
            cvode,
            "  threadData->currentErrorStage = ERROR_EVENTSEARCH;\n\n"
            "  data->localData[0]->timeValue = time;\n",
            "  threadData->currentErrorStage = ERROR_EVENTSEARCH;\n\n"
            "  data->localData[0]->timeValue = time;\n" + INPUT_RAMP_HOOK,
        ),
    )


LAPACK = "simulation/solver/linearSolverLapack.c"
LAPACK_H = "simulation/solver/linearSolverLapack.h"


def linear_solver_edits() -> tuple[SourceEdit, ...]:
    """Edits to OpenModelica 1.27.1's LAPACK linear solver, see LINEAR_REFINE.

    Models without linear systems omit these runtime sources entirely.
    """
    return (
        # In lhre's Orion build of VehicleFMI, half the run time went to one
        # torn linear system of 20 unknowns. OpenModelica evaluates its
        # matrix column by column and factors it again at every call. Most
        # calls can reuse the last factors, see LINEAR_REFINE.
        SourceEdit(
            LAPACK_H,
            "  rtclock_t timeClock;             /* time clock */\n"
            "\n"
            "} DATA_LAPACK;\n",
            "  rtclock_t timeClock;             /* time clock */\n"
            "\n"
            "  int boblibHaveFactors;  /* A holds the LU factors of a fresh solve */\n"
            "  double *boblibLast;     /* last solution, the refinement's start */\n"
            "  double *boblibStart;    /* x on entry, restored if refinement fails */\n"
            "} DATA_LAPACK;\n",
        ),
        SourceEdit(
            LAPACK,
            "  data->A = _omc_createMatrix(size, size, NULL);\n",
            "  data->A = _omc_createMatrix(size, size, NULL);\n"
            "  data->boblibLast = (double*) calloc(size, sizeof(double));\n"
            "  data->boblibStart = (double*) calloc(size, sizeof(double));\n"
            "  assertStreamPrint(NULL, data->boblibLast && data->boblibStart,\n"
            "                    \"Could not allocate data for linear solver lapack.\");\n",
        ),
        SourceEdit(
            LAPACK,
            "  _omc_destroyMatrix(data->A);\n",
            "  _omc_destroyMatrix(data->A);\n"
            "  free(data->boblibLast);\n"
            "  free(data->boblibStart);\n",
        ),
        SourceEdit(
            LAPACK,
            "/*! \\fn solve linear system with lapack method\n",
            LINEAR_REFINE.replace("PASSES", str(LINEAR_REFINE_PASSES)).replace(
                "TOLERANCE", repr(LINEAR_REFINE_TOLERANCE)
            )
            + "/*! \\fn solve linear system with lapack method\n",
        ),
        SourceEdit(
            LAPACK,
            "  _omc_setMatrixData(solverData->A, systemData->parDynamicData[omc_get_thread_num()].A);\n"
            "\n",
            "  _omc_setMatrixData(solverData->A, systemData->parDynamicData[omc_get_thread_num()].A);\n"
            "\n"
            "  if (1 == systemData->method && systemData->size > 1 && !reuseMatrixJac\n"
            "      && solverData->boblibHaveFactors\n"
            "      && boblibRefineLapack(solverData, systemData, &resUserData, sysNumber))\n"
            "  {\n"
            "    /* Update the inner equations at the solution and check it as below. */\n"
            "    wrapper_fvec_lapack(solverData->x, solverData->work, &iflag, &resUserData, sysNumber);\n"
            "    residualNorm = _omc_euclideanVectorNorm(solverData->work);\n"
            "    if (residualNorm <= 1e-4)\n"
            "    {\n"
            "      memcpy(solverData->boblibLast, solverData->x->data,\n"
            "             systemData->size * sizeof(double));\n"
            "      return 1;\n"
            "    }\n"
            "    /* Leave the verdict to the fresh solve. */\n"
            "    memcpy(solverData->x->data, solverData->boblibStart,\n"
            "           systemData->size * sizeof(double));\n"
            "  }\n"
            "\n",
        ),
        SourceEdit(
            LAPACK,
            "           (int*) &systemData->size,\n"
            "           &solverData->info);\n"
            "\n"
            "  } /* further Jacobian evaluations */\n",
            "           (int*) &systemData->size,\n"
            "           &solverData->info);\n"
            "    solverData->boblibHaveFactors = 0 == solverData->info;\n"
            "\n"
            "  } /* further Jacobian evaluations */\n",
        ),
        SourceEdit(
            LAPACK,
            "  }\n"
            "\n"
            "  return success;\n"
            "}\n",
            "  }\n"
            "\n"
            "  if (1 == success && 1 == systemData->method && !reuseMatrixJac)\n"
            "    memcpy(solverData->boblibLast, solverData->x->data, systemData->size * sizeof(double));\n"
            "  return success;\n"
            "}\n",
        ),
    )


HOMOTOPY = "simulation/solver/nonlinearSolverHomotopy.c"


def homotopy_edits() -> tuple[SourceEdit, ...]:
    """Return the initial guess when OpenModelica's nonlinear solver accepts it.

    OMC 1.27.1 accepts x0 here, but returns the stale working vector x. Models
    without nonlinear systems omit this runtime source entirely.
    """
    old = (
        "        success = NLS_SOLVED;\n"
        "        /* take the solution */\n"
        "        vecCopy(homotopyData->n, homotopyData->x, nlsData->nlsx);\n"
        "        /* reset continous flag */"
    )
    return (SourceEdit(HOMOTOPY, old, old.replace("homotopyData->x,", "homotopyData->x0,")),)


def split_initializer(source: str, name: str) -> str:
    """Bound Clang's work per function without altering metadata assignments."""
    signature = f'void {name}_read_input_fmu(MODEL_DATA* modelData)'
    head, tail = source.split(signature, 1)
    if tail.endswith('}'):
        tail += '\n'
    if not tail.startswith('\n{\n') or not tail.endswith('}\n'):
        raise ValueError('Unsupported OMC FMI initializer layout')
    body = tail[3:-2].splitlines(keepends=True)
    if not all(line.rstrip().endswith(';') and line.lstrip().startswith(
            ('modelData->', 'put_real_element(')) for line in body):
        raise ValueError('Initializer contains more than metadata assignments')
    chunks = [body[i:i+2000] for i in range(0, len(body), 2000)]
    result = head
    for i, chunk in enumerate(chunks):
        result += (f'static void metadata_chunk_{i}(MODEL_DATA* modelData) {{\n'
                   + ''.join(chunk) + '}\n')
    result += signature + ' {\n' + ''.join(
        f'  metadata_chunk_{i}(modelData);\n' for i in range(len(chunks))) + '}\n'
    restored = [line for line in result.splitlines(keepends=True)
                if line.lstrip().startswith(('modelData->', 'put_real_element('))]
    if restored != body:
        raise ValueError('Initializer rewrite changed assignment order')
    return result


# Any spelling of a BobLib include directory, for example through a symlinked
# root or with Windows separators. Quotes, spaces and parentheses end a path.
ABSOLUTE_INCLUDE = re.compile(r'[^\s"\'()]*BobLib[\\/]+Resources[\\/]+Include\b', re.IGNORECASE)
RELOCATABLE_INCLUDE = '${CMAKE_CURRENT_SOURCE_DIR}/boblib_include'


def embed_native_headers(root: Path, sources: Path) -> dict[str, str]:
    """Keep BobLib's external C include closure inside the source FMU.

    Fail if a CMake file still names an absolute BobLib include path after the
    rewrite. Such an FMU does not rebuild from its sources on another machine.
    """
    include = root / 'BobLib/Resources/Include'
    if not include.is_dir():
        raise FileNotFoundError(f'BobLib native header directory {include} is missing. '
                                'The source FMU cannot embed its headers.')
    if not (sources / 'CMakeLists.txt').is_file():
        raise FileNotFoundError(f'{sources / "CMakeLists.txt"} is missing. '
                                'The exporter cannot make the include path relative.')
    destination = sources / 'boblib_include'
    destination.mkdir(exist_ok=True)
    hashes = {}
    for path in sorted(include.rglob('*')):
        if path.is_file():
            target = destination / path.relative_to(include)
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(path, target)
            hashes[str(target.relative_to(sources))] = hashlib.sha256(target.read_bytes()).hexdigest()
    for name in ('CMakeLists.txt', 'CMakeLists.txt.in'):
        path = sources / name
        if path.is_file():
            text = path.read_text().replace(str(include), RELOCATABLE_INCLUDE)
            stale = sorted(set(ABSOLUTE_INCLUDE.findall(text)))
            if stale:
                raise RuntimeError(
                    f'{path} still names an absolute BobLib include path: {", ".join(stale)}. '
                    f'The exporter expected {include}. The source FMU would not rebuild on '
                    'another machine. Load BobLib from the expected path.')
            path.write_text(text)
    return hashes


# After each CVODE step, OpenModelica evaluates every equation of the model to
# check for events. The event functions of a car depend on its drivetrain and rear
# wheels, not on its tires, aero or equations of motion. In the Lite FMU that is
# about 170 of 930 equations. event_check_equations keeps only the equations that
# the event functions depend on, in the same order. The values that they give are
# the same, so an event is found exactly as before.
#
# A test sets boblib_check_events. Each event check then also proves the choice of
# equations, without trust in the reader below for what an equation writes:
# 1. Once, move all variables a little and evaluate all equations. A variable that
#    stays where it was moved to has no equation here, such as a state.
# 2. Make each other variable wrong: far off, or 1% if a kept equation gives it,
#    because an implicit equation starts from its last solution. NaN is no use
#    here: a nonlinear solver fails on it before there is a value to compare.
# 3. Evaluate the kept equations, and then all equations from the original values.
# The step fails when an event function or a value behind it differs. The values
# matter: an event function gives only 1 or -1, so it can agree by chance. They may
# differ by the tolerance of the implicit equations.
EVENT_CHECK = r"""/* BobLib export: see EVENT_CHECK in BobLib's Tools/fmu_runtime.py. */
int boblib_check_events = 0;
long boblib_event_checks = 0;

static void boblibNeededEquations(DATA *data, threadData_t *threadData)
{
@NEEDED@}

static void boblibAllEquations(DATA *data, threadData_t *threadData)
{
@ALL@}

static double boblibMoved(double value)
{
  return 1.01 * value + 1e-3;
}

static void boblibCheckEvents(DATA *data, threadData_t *threadData)
{
  static const int used[] = {@USED@-1};      /* the kept equations or the events use them */
  static const int results[] = {@RESULTS@-1};  /* the kept equations give them */
  static const int skippedBooleans[] = {@BOOLEANS@-1};
  static char *hasEquation = NULL;
  const long nEvents = data->modelData->nZeroCrossings;
  const long nReals = data->modelData->nVariablesReal;
  const long nBooleans = data->modelData->nVariablesBoolean;
  modelica_real *reals = data->localData[0]->realVars;
  modelica_boolean *booleans = data->localData[0]->booleanVars;
  double *needed = (double*) malloc(2 * (nEvents + nReals) * sizeof(double)
                                    + nBooleans * sizeof(modelica_boolean));
  double *all = needed + nEvents;
  modelica_real *realsBefore = all + nEvents;
  modelica_real *realsNeeded = realsBefore + nReals;
  modelica_boolean *booleansBefore = (modelica_boolean*) (realsNeeded + nReals);
  long i;
  int k, wrong = -1, same;
  if (!needed)
    throwStreamPrint(threadData, "BobLib: no memory for the event check test.");
  memcpy(realsBefore, reals, nReals * sizeof(modelica_real));
  memcpy(booleansBefore, booleans, nBooleans * sizeof(modelica_boolean));
  if (!hasEquation)
  {
    hasEquation = (char*) calloc(nReals + 1, 1);
    for (i = data->modelData->nStates; i < nReals; i++)
      reals[i] = boblibMoved(realsBefore[i]);
    boblibAllEquations(data, threadData);
    for (i = data->modelData->nStates; i < nReals; i++)
      hasEquation[i] = reals[i] != boblibMoved(realsBefore[i]);
    memcpy(reals, realsBefore, nReals * sizeof(modelica_real));
    memcpy(booleans, booleansBefore, nBooleans * sizeof(modelica_boolean));
  }
  for (i = 0; i < nReals; i++)
    if (hasEquation[i])
      reals[i] = 1.5 * realsBefore[i] + 1;
  for (k = 0; results[k] >= 0; k++)
  {
    i = data->simulationInfo->realVarsIndex[results[k]];
    if (hasEquation[i])
      reals[i] = boblibMoved(realsBefore[i]);
  }
  for (k = 0; skippedBooleans[k] >= 0; k++)
    booleans[data->simulationInfo->booleanVarsIndex[skippedBooleans[k]]] ^= 1;
  boblibNeededEquations(data, threadData);
  @NAME@_function_ZeroCrossings(data, threadData, needed);
  memcpy(realsNeeded, reals, nReals * sizeof(modelica_real));
  memcpy(reals, realsBefore, nReals * sizeof(modelica_real));
  memcpy(booleans, booleansBefore, nBooleans * sizeof(modelica_boolean));
  boblibAllEquations(data, threadData);
  @NAME@_function_ZeroCrossings(data, threadData, all);
  for (k = 0; used[k] >= 0 && wrong < 0; k++)
  {
    i = data->simulationInfo->realVarsIndex[used[k]];
    /* A NaN fails this too. */
    if (!(fabs(realsNeeded[i] - reals[i]) <= 1e-6 * fmax(1.0, fabs(reals[i]))))
      wrong = used[k];
  }
  same = 0 == memcmp(needed, all, nEvents * sizeof(double));
  free(needed);
  boblib_event_checks++;
  if (!same || wrong >= 0)
    throwStreamPrint(threadData, "BobLib: the event check skips an equation that it needs"
                     " (real variable %d is wrong).", wrong);
}

"""

# Comments, strings and the space around them do not change what C does.
NOT_CODE = re.compile(r'/\*.*?\*/|//[^\n]*|"(?:\\.|[^"\\])*"', re.DOTALL)
# A space that separates two words, or two operators such as in "a - -b".
NEEDED_SPACE = re.compile(r"(?<=\w) (?=\w)|(?<=([-+&])) (?=\1)")


def plain_code(text: str) -> str:
    """The C code without comments, strings and the space that it does not need."""
    text = NOT_CODE.sub(lambda match: '""' if match[0].startswith('"') else " ", text)
    text = re.sub(r"\s+", " ", text)
    kept = {match.start() for match in NEEDED_SPACE.finditer(text)}
    return "".join(c for k, c in enumerate(text) if c != " " or k in kept)


# The patterns below read plain_code.
_VARIABLE = (
    r"\(data->localData\[0\]->(?P<kind>\w+)Vars\[data->simulationInfo->(?P=kind)VarsIndex\[(?P<index>\d+)\]\]\)"
)
VARIABLE = re.compile(_VARIABLE)
VARIABLE_ARRAY = re.compile(
    r"\b(?P<type>real|integer|boolean)_array_create\(&(?P<array>tmp\d+),\(\(modelica_(?P=type)\*\)"
    r"&\(" + _VARIABLE + r"\)\),\d+(?P<sizes>(?:,\(_index_t\)\d+)+)\);"
)
OPERATOR = re.compile(r"<<=|>>=|[-+*/%&|^]=|[=!<>]=|\+\+|--|=")
COMPARISONS = {"==", "!=", "<=", ">="}
# What an assignment can change apart from a model variable and a local name:
# what the solver of a system starts from, its Jacobian and the error state.
OTHER_TARGET = re.compile(
    r"(?:threadData->lastEquationSolved"
    r"|data->simulationInfo->(?:needToReThrow|callStatistics\.\w+|nonlinearSystemData\[\d+\]\.nlsxOld\[\d+\])"
    r"|jacobian->(?:tmp|result)Vars\[\d+\])"
)
SOLVER = re.compile(r"\bsolve_(?:linear|nonlinear)_system\b")
SYSTEM_CALL = re.compile(r"solve_(linear|nonlinear)_system\(data,threadData,(\d+)[,)]")
# The model has a table of its systems. Each entry has fields such as residualFunc.
SYSTEM = re.compile(r"(?<!->)\b(linear|nonLinear)SystemData(?=\[|->\w+=)")
SYSTEM_FIELD = re.compile(r"\[(\d+)\]\.(\w+)")
SYSTEM_VALUE = re.compile(r"=(?:-?\d+|&?([A-Za-z_]\w*));")
# These set up a system or give its unknowns. They do not take part in a solution.
SYSTEM_SETUP = re.compile(r"initial|free|getIterationVars|eqn_simcode_indices")
# Calls that may get the whole model: the solvers above, and a comparison that
# uses only its arguments and the relations of the last event.
MODEL_CALLS = {"solve_linear_system", "solve_nonlinear_system", "relationhysteresis"}


class UnknownCode(Exception):
    """Generated C whose use of the model variables this export does not know."""


def _caller(text: str, position: int) -> str:
    """The function that has the text at ``position`` as an argument, or ''."""
    depth = 0
    for k in range(position - 1, -1, -1):
        if text[k] == ")":
            depth += 1
        elif text[k] == "(":
            if depth == 0:
                name = re.search(r"\w+$", text[:k])
                return name[0] if name else ""
            depth -= 1
        elif text[k] == ";" and depth == 0:
            break
    return ""


def _target_start(text: str, end: int) -> int:
    """The start of the C expression that ends at ``end``, such as ``a->b[c(d)]``."""
    k = end
    while k > 0:
        if text[k - 1] in ")]":
            depth = 0
            while k > 0:
                k -= 1
                depth += (text[k] in ")]") - (text[k] in "([")
                if depth == 0:
                    break
        elif re.match(r"\w", text[k - 1]):
            while k > 0 and re.match(r"\w", text[k - 1]):
                k -= 1
        else:
            break
        if text[:k].endswith("->"):
            k -= 2
        elif text[:k].endswith("."):
            k -= 1
        elif not re.match(r"[\[(]", text[k]):
            break  # The first name of the expression.
    return k


class _ModelCode:
    """The C functions of a model and the variables that each one uses.

    A variable is its type and its index, for example ("real", 12).
    """

    def __init__(self, sources: Path, name: str) -> None:
        self.bodies: dict[str, str] = {}
        self.repeated: set[str] = set()
        self.systems: dict[tuple[str, str], dict[str, set[str]]] = {}
        self.own: dict[str, tuple[set, set]] = {}
        for path in sorted(sources.glob(f"{name}*.c")):
            text = path.read_bytes().decode("utf-8").replace("\r\n", "\n")
            self._read_functions(text)
            if "SystemData" in text:
                self._read_systems(plain_code(text))

    def _read_systems(self, code: str) -> None:
        for match in SYSTEM.finditer(code):
            field = SYSTEM_FIELD.match(code, match.end())
            if field and SYSTEM_SETUP.match(field[2]):
                continue
            value = SYSTEM_VALUE.match(code, field.end()) if field else None
            if not field or not value:
                raise UnknownCode("the model sets up a system in an unknown way")
            if value[1] and value[1] != "NULL":
                functions = self.systems.setdefault((match[1].lower(), field[1]), {})
                functions.setdefault(field[2], set()).add(value[1])

    def _system_functions(self, function: str) -> set[str]:
        """What solves the systems that ``function`` solves."""
        body = self.bodies[function]
        found: set[str] = set()
        for match in SOLVER.finditer(body):
            call = SYSTEM_CALL.match(body, match.start())
            functions = self.systems.get((call[1], call[2]), {}) if call else {}
            # A linear system without a residual has a matrix and a right-hand side.
            if "residualFunc" not in functions and not (
                call and call[1] == "linear" and {"setA", "setb"} <= functions.keys()
            ):
                raise UnknownCode(f"{function} solves an unknown system")
            found = found.union(*functions.values())
        return found

    def _read_functions(self, text: str) -> None:
        function = heading = ""
        body: list[str] = []
        for line in text.splitlines(keepends=True):
            if line == "{\n":
                match = re.search(r"(\w+)\(", heading)
                function, body = (match[1] if match else ""), []
            elif line.startswith("}") and function:
                if function in self.bodies:
                    self.repeated.add(function)
                self.bodies[function] = plain_code("".join(body))
                function = ""
            elif function:
                body.append(line)
            if line.strip() and not line[0].isspace():
                heading = line

    def _own_variables(self, function: str) -> tuple[set, set]:
        """The variables that the text of ``function`` reads and writes."""
        if function in self.own:
            return self.own[function]
        body = self.bodies[function]
        without_arrays = VARIABLE_ARRAY.sub("", body)
        reads: set[tuple[str, int]] = set()
        writes: set[tuple[str, int]] = set()
        for match in VARIABLE_ARRAY.finditer(body):
            size = math.prod(int(n) for n in re.findall(r"\)(\d+)", match["sizes"]))
            first = int(match["index"])
            elements = {(match["kind"], first + k) for k in range(size)}
            reads |= elements
            # A function gets an input array by value. Take any other use as an output.
            uses = re.finditer(rf"&?\b{match['array']}\b", without_arrays)
            if not all(self._only_reads(without_arrays, use) for use in uses):
                writes |= elements
        body = without_arrays
        assigned = self._assigned(function, body)
        for match in VARIABLE.finditer(body):
            variable = (match["kind"], int(match["index"]))
            operator = assigned.get(match.start())
            if operator:
                writes.add(variable)
            if operator != "=":
                reads.add(variable)
            if re.search(r"(?<!&)&\(*$", body[: match.start()]):
                # A Modelica function gives its second and later outputs this way.
                if not _caller(body, match.start()).startswith("omc_"):
                    raise UnknownCode(f"{function} takes the address of a variable")
                writes.add(variable)
        rest = VARIABLE.sub("", body)
        if re.search(r"localData(?!\[0\]->timeValue\b|\[[1-9]\]->)|simulationInfo(?!->)", rest):
            raise UnknownCode(f"{function} uses the model variables in an unknown way")
        for match in re.finditer(r"\b(?:data|userData)\b(?!->)", rest):
            caller = _caller(rest, match.start())
            if caller and caller not in MODEL_CALLS and caller not in self.bodies:
                raise UnknownCode(f"{function} gives the model to {caller}")
        self.own[function] = reads, writes
        return reads, writes

    @staticmethod
    def _assigned(function: str, body: str) -> dict[int, str]:
        """Where ``body`` assigns a model variable, and with which operator."""
        assigned = {}
        for match in OPERATOR.finditer(body):
            if match[0] in COMPARISONS:
                continue
            if match[0] in ("++", "--") and not re.search(r"[\w)\]]$", body[: match.start()]):
                if re.match(r"\(*\w+(?!\w|->|\.)", body[match.end() :]):
                    continue  # It counts a local name.
                raise UnknownCode(f"{function} assigns something unknown")
            start = _target_start(body, match.start())
            target = body[start : match.start()]
            variable = re.fullmatch(r"\(*(" + _VARIABLE + r")\)*", target)
            if not variable:
                # In "if (c) (v) = 1;", the condition looks like a part of the target.
                variable = re.search("(" + _VARIABLE + r")$", target)
            if variable:
                assigned[start + variable.start(1)] = match[0]
            elif "->" in target and not OTHER_TARGET.fullmatch(target):
                raise UnknownCode(f"{function} assigns something unknown")
        return assigned

    @staticmethod
    def _only_reads(text: str, use: re.Match) -> bool:
        if re.search(r"(?:^|[;{}])\w+_array $", text[: use.start()]):
            return True  # its declaration
        caller = _caller(text, use.start())
        if caller == "index_alloc_real_array":
            return not re.search(r"index_alloc_real_array\($", text[: use.start()])
        return not use[0].startswith("&") and (
            caller.startswith(("omc_", "mul_")) or caller.endswith("_wrap_vars")
        )

    def variables(self, function: str) -> tuple[set, set]:
        """The variables that ``function`` and all that it calls read and write."""
        reads: set[tuple[str, int]] = set()
        writes: set[tuple[str, int]] = set()
        seen: set[str] = set()
        todo = [function]
        while todo:
            name = todo.pop()
            if name in seen:
                continue
            seen.add(name)
            if name not in self.bodies or name in self.repeated:
                raise UnknownCode(f"{name} has no single definition")
            body = self.bodies[name]
            own_reads, own_writes = self._own_variables(name)
            reads |= own_reads
            writes |= own_writes
            todo += self._system_functions(name)
            # Any mention counts: a call, or an entry in a table of functions.
            todo += set(re.findall(r"\w+", body)) & self.bodies.keys()
        return reads, writes


def event_check_equations(sources: Path, name: str) -> tuple[int, int]:
    """Keep only the equations that the event functions of ``name`` depend on.

    Returns the number of equations that stay and the number before. When the
    generated C holds something unknown, all equations stay, because a missing one
    could hide an event.
    """
    path = sources / f"{name}_05evt.c"
    text = path.read_bytes().decode("utf-8")
    newline = "\r\n" if "\r\n" in text else "\n"
    text = text.replace("\r\n", "\n")
    signature = f"int {name}_function_ZeroCrossingsEquations(DATA *data, threadData_t *threadData)\n{{\n"
    count = "data->simulationInfo->callStatistics.functionZeroCrossingsEquations++;"
    if text.count(signature) != 1:
        raise RuntimeError(f"{path} no longer matches the code this export edits. "
                           "Check whether this OpenModelica version still needs the edit.")
    start = text.index(signature)
    end = text.index("\n}\n", start) + 3
    equation = re.compile(rf"\b{name}_eqFunction_\d+\b")
    equations = equation.findall(text[start:end])
    if not equations:
        return 0, 0
    size = len(equations)
    known = (
        f"{signature}{count} static void (*const eqFunctions[{size}])(DATA*, threadData_t*) = "
        f"{{{', '.join(equations)}}}; for (int id = 0; id < {size}; id++) "
        "{ eqFunctions[id](data, threadData); } return 0; }"
    )
    try:
        # The new function does no more than this, so the old one must not either.
        if plain_code(text[start:end]) != plain_code(known) or len(set(equations)) != size:
            raise UnknownCode("the event check has an unknown form")
        model = _ModelCode(sources, name)
        used = {e: model.variables(e) for e in equations}
        needed_variables = set(model.variables(f"{name}_function_ZeroCrossings")[0])
    except UnknownCode as unknown:
        print(f"{name}: the event check keeps all {len(equations)} equations, because {unknown}.")
        return len(equations), len(equations)
    # An equation can use a value of an earlier or, for a kept value, a later one.
    needed: set[str] = set()
    grew = True
    while grew:
        grew = False
        for e in reversed(equations):
            if e not in needed and used[e][1] & needed_variables:
                needed.add(e)
                needed_variables |= used[e][0]
                grew = True
    kept = [e for e in equations if e in needed]
    results = set().union(*(used[e][1] for e in kept))
    skipped = set().union(*(used[e][1] for e in equations if e not in needed)) - needed_variables - results

    def calls(names: list[str]) -> str:
        return "".join(f"  {e}(data, threadData);\n" for e in names)

    def indexes(variables: set, kind: str) -> str:
        return "".join(f"{index}, " for k, index in sorted(variables) if k == kind)

    check = EVENT_CHECK
    for mark, code in {
        "@NEEDED@": calls(kept),
        "@ALL@": calls(equations),
        "@USED@": indexes(needed_variables | results, "real"),
        "@RESULTS@": indexes(results, "real"),
        "@BOOLEANS@": indexes(skipped, "boolean"),
        "@NAME@": name,
    }.items():
        check = check.replace(mark, code)
    declaration = f"int {name}_function_ZeroCrossings(DATA *data, threadData_t *threadData, double *gout);\n\n"
    text = (
        text[:start] + declaration + check + signature
        + f"  {count}\n"
        "  if (boblib_check_events)\n"
        "    boblibCheckEvents(data, threadData);\n"
        "  boblibNeededEquations(data, threadData);\n"
        "  return 0;\n}\n" + text[end:]
    )
    path.write_bytes(text.replace("\n", newline).encode("utf-8"))
    return len(kept), len(equations)



def source_edits(sources: Path) -> tuple[SourceEdit, ...]:
    """Every edit that applies to the FMU sources in ``sources``."""
    edits = instance_edits() + solver_edits() + tolerance_edits() + event_edits() + input_ramp_edits()
    if (sources / HOMOTOPY).is_file():
        edits += homotopy_edits()
    if (sources / LAPACK).is_file():
        edits += linear_solver_edits()
    return edits


def apply_edits(sources: Path, edits: tuple[SourceEdit, ...]) -> None:
    """Apply each edit, which must match exactly once.

    A changed OpenModelica then stops the export instead of building an FMU
    without the edit.
    """
    for edit in edits:
        path = sources / edit.path
        # Bytes keep the line endings as OpenModelica wrote them.
        text = path.read_bytes().decode("utf-8")
        if text.count(edit.old) != 1:
            raise RuntimeError(
                f"{path} no longer matches the code this export edits. "
                "Check whether this OpenModelica version still needs the edit."
            )
        path.write_bytes(text.replace(edit.old, edit.new).encode("utf-8"))


def prepare_sources(sources: Path, name: str, package_root: Path) -> dict[str, str]:
    """Correct the sources that OpenModelica 1.27.1 writes for FMU ``name``.

    Both exporters call this, so every FMU gets the same runtime. Returns the
    hashes of BobLib's C headers, which the FMU then carries with it.
    """
    hashes = embed_native_headers(package_root, sources)
    initializer = sources / f"{name}_init_fmu.c"
    initializer.write_text(split_initializer(initializer.read_text(encoding="utf-8"), name), encoding="utf-8")
    apply_edits(sources, source_edits(sources))
    event_check_equations(sources, name)
    # Optimizing hundreds of thousands of assignments that run once takes
    # clang many minutes and gains nothing.
    with (sources / "CMakeLists.txt").open("a", encoding="utf-8") as stream:
        stream.write(
            f'\nset_source_files_properties({name}_init_fmu.c PROPERTIES COMPILE_OPTIONS "-O0")\n'
        )
    return hashes
