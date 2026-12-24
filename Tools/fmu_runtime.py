"""The runtime that BobLib's co-simulation FMUs share.

OpenModelica 1.27.1 writes a source FMU with its own solver runtime. This module
corrects that runtime and makes the sources buildable on any machine. Both
exporters use it: ``Tests/modelica_fmu_export.py`` for a model of your own and
``Tools/export_fmu.py`` for BobLib's vehicle catalog.
"""
from __future__ import annotations

import hashlib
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

# After each step CVODE asks whether an event threshold was crossed, and
# OpenModelica answers by evaluating the whole model again. Newton's iteration
# has just evaluated it at the same time, at a state that differs from the
# accepted one only by the last correction. When that difference is at most
# EVENT_REUSE_TOLERANCES times the integration tolerance in every state, test the
# thresholds with the values already computed. If they show a crossing, evaluate
# the model at the accepted state and decide with those values: in a stiff model
# a small change in a state can move an algebraic variable over a threshold that
# it has not reached. A crossing that the old values miss shows in the next
# check. A step makes about 1.4 evaluations and one such check, so this saves a
# third of all evaluations. The first check of a communication step always
# evaluates the model, because the importer may have changed the inputs.
EVENT_REUSE_TOLERANCES = 30
EVENT_REUSE = r"""/* BobLib export: whether the model still holds its values for (time, y), see
 * EVENT_REUSE_TOLERANCES in BobLib's Tools/fmu_runtime.py. */
static int boblibNearLastPoint(CVODE_SOLVER *cvodeData, double time, N_Vector y)
{
  long int i;
  if (!cvodeData->boblibHavePoint || time != cvodeData->boblibTime
      || CVodeGetErrWeights(cvodeData->cvode_mem, cvodeData->boblibWeight) != CV_SUCCESS)
    return 0;
  for (i = 0; i < cvodeData->N; i++)
    /* Also stops on NaN. */
    if (!(fabs(NV_Ith_S(y, i) - NV_Ith_S(cvodeData->boblibPoint, i))
          * NV_Ith_S(cvodeData->boblibWeight, i) <= REUSE_TOLERANCES))
      return 0;
  return 1;
}

"""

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


def event_edits() -> tuple[SourceEdit, ...]:
    """Edits that find state events inside a communication step."""
    cvode = "simulation/solver/cvode_solver.c"
    interface = "fmi-export/fmu2_model_interface.c"
    return (
        # State events were only detected at the end of a communication step,
        # so events such as a reset happened late. Let CVODE find them inside
        # the step (it already does outside FMUs). Its root function must read
        # the states CVODE passes, as the right-hand side function does.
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


def equation_numbers(sources: Path, name: str, function: str) -> set[str] | None:
    """The equations that a generated function evaluates, by OpenModelica's index.

    None when no such function exists, for example for a model without states.
    """
    pattern = re.compile(
        rf"^(?:static )?\w+ {re.escape(function)}\(.*?\n\{{\n(.*?)^\}}", re.MULTILINE | re.DOTALL
    )
    bodies = [
        match.group(1)
        for path in sorted(sources.glob(f"{name}*.c"))
        for match in pattern.finditer(path.read_text(encoding="utf-8"))
    ]
    if len(bodies) > 1:
        raise RuntimeError(f"Expected one {function} in {sources}, found {len(bodies)}")
    if not bodies:
        return None
    return set(re.findall(rf"\b{re.escape(name)}_eqFunction_(\d+)\b", bodies[0]))


def event_reuse_edits() -> tuple[SourceEdit, ...]:
    """Edits that reuse a model evaluation in the event check, see EVENT_REUSE_TOLERANCES."""
    cvode = "simulation/solver/cvode_solver.c"
    rhs = "int cvodeRightHandSideODEFunction(realtype time, N_Vector y, N_Vector ydot, void *userData)\n{"
    enter = '  infoStreamPrint(OMC_LOG_SOLVER_V, 1, "### eval cvodeRightHandSideODEFunction ###");\n'
    roots = '  infoStreamPrint(OMC_LOG_SOLVER_V, 1, "### eval rootsFunctionCVODE ###");\n'
    evaluate = (
        "  {\n"
        "    long int i;\n"
        "    for (i = 0; i < cvodeData->N; i++)\n"
        "    {\n"
        "      data->localData[0]->realVars[i] = NV_Ith_S(y, i);\n"
        "    }\n"
        "  }\n"
        "  /* eval needed equations (exclude from timer) */\n"
        "  data->callback->function_ZeroCrossingsEquations(data, threadData);\n"
    )
    crossings = "  data->callback->function_ZeroCrossings(data, threadData, gout);\n"
    start = "  N_VSetArrayPointer(states, cvodeData->y);\n"
    return (
        SourceEdit(
            "simulation/solver/cvode_solver.h",
            "  CVODE_USERDATA *simData;\n",
            "  CVODE_USERDATA *simData;\n"
            "  N_Vector boblibPoint;   /* states of the last right-hand side */\n"
            "  N_Vector boblibWeight;  /* CVODE's error weights */\n"
            "  double boblibTime;      /* time of the last right-hand side */\n"
            "  int boblibHavePoint;    /* the model still holds its values */\n"
            "  double *boblibSigns;    /* the last result of the event check */\n",
        ),
        SourceEdit(cvode, rhs, EVENT_REUSE.replace("REUSE_TOLERANCES))", f"{EVENT_REUSE_TOLERANCES}))") + rhs),
        SourceEdit(
            cvode,
            "  int saveJumpState;\n\n" + roots,
            "  int saveJumpState, reuse;\n"
            "  const size_t signs = data->modelData->nZeroCrossings * sizeof(double);\n\n" + roots,
        ),
        SourceEdit(cvode, enter, "  cvodeData->boblibHavePoint = 0;\n" + enter),
        SourceEdit(
            cvode,
            "  /* TODO: Scale result */\n\n  success = 1;\n",
            "  /* TODO: Scale result */\n\n"
            "  N_VScale(1.0, y, cvodeData->boblibPoint);\n"
            "  cvodeData->boblibTime = time;\n"
            "  cvodeData->boblibHavePoint = 1;\n"
            "  success = 1;\n",
        ),
        SourceEdit(
            cvode,
            "  /* Allocate CVODE memory block */\n",
            "  cvodeData->boblibPoint = N_VNew_Serial(cvodeData->N);\n"
            "  cvodeData->boblibWeight = N_VNew_Serial(cvodeData->N);\n"
            "  cvodeData->boblibHavePoint = 0;\n"
            "  assertStreamPrint(threadData, cvodeData->boblibPoint && cvodeData->boblibWeight,\n"
            '                    "SUNDIALS_ERROR: N_VNew_Serial failed - returned NULL pointer.");\n'
            "  cvodeData->boblibSigns = (double *)calloc(data->modelData->nZeroCrossings + 1, sizeof(double));\n"
            "  assertStreamPrint(threadData, NULL != cvodeData->boblibSigns,\n"
            '                    "Could not allocate the event check.");\n\n'
            "  /* Allocate CVODE memory block */\n",
        ),
        SourceEdit(
            cvode,
            "  /* Free work arrays */\n",
            "  /* Free work arrays */\n"
            "  N_VDestroy_Serial(cvodeData->boblibPoint);\n"
            "  N_VDestroy_Serial(cvodeData->boblibWeight);\n"
            "  free(cvodeData->boblibSigns);\n",
        ),
        SourceEdit(
            cvode,
            evaluate + crossings,
            "  reuse = boblibNearLastPoint(cvodeData, time, y);\n"
            "  if (reuse)\n"
            "    data->callback->function_ZeroCrossings(data, threadData, gout);\n"
            "  if (!reuse || memcmp(gout, cvodeData->boblibSigns, signs) != 0)\n"
            "  {\n"
            "    cvodeData->boblibHavePoint = 0;\n"
            + "".join(f"  {line}\n" for line in (evaluate + crossings).splitlines())
            + "  }\n"
            "  memcpy(cvodeData->boblibSigns, gout, signs);\n",
        ),
        SourceEdit(cvode, start, "  cvodeData->boblibHavePoint = 0;\n" + start),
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


def source_edits(sources: Path, name: str) -> tuple[SourceEdit, ...]:
    """Every edit that applies to the sources of FMU ``name`` in ``sources``."""
    edits = instance_edits() + solver_edits() + tolerance_edits() + event_edits() + input_ramp_edits()
    # The right-hand side must evaluate all that the event check needs.
    events = equation_numbers(sources, name, f"{name}_function_ZeroCrossingsEquations")
    rates = equation_numbers(sources, name, "functionODE_system0")
    # No equations in the right-hand side means that this parser missed them.
    if events is not None and rates and events <= rates:
        edits += event_reuse_edits()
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
    apply_edits(sources, source_edits(sources, name))
    # Optimizing hundreds of thousands of assignments that run once takes
    # clang many minutes and gains nothing.
    with (sources / "CMakeLists.txt").open("a", encoding="utf-8") as stream:
        stream.write(
            f'\nset_source_files_properties({name}_init_fmu.c PROPERTIES COMPILE_OPTIONS "-O0")\n'
        )
    return hashes
