#!/usr/bin/env python3
from __future__ import annotations

import argparse
import contextlib
import json
import os
import shutil
import signal
import subprocess
import tempfile
import zipfile
from dataclasses import dataclass
from pathlib import Path

MODELICA_VERSION = "4.1.0"
VEHICLE_INTERFACES_VERSION = "2.0.2"
OMC_COMMAND_LINE_OPTIONS = (
    "--matchingAlgorithm=PFPlusExt "
    "--indexReductionMethod=dynamicStateSelection "
    "-d=initialization,NLSanalyticJacobian,disableStartCalc "
    "--maxSizeLinearTearing=5000 "
    "--generateDynamicJacobian=none"
)
# Without a solver flag, the co-simulation FMU integrates with explicit Euler
# at the communication step.
FMI_COMMAND_LINE_OPTIONS = "--fmiFlags=s:cvode"
FMU_NAME = "VehicleFMI"
# VehicleFMI with headless = true, as for batch runs: no MultiBody animation geometry.
EXPORT_MODEL = (
    f"model {FMU_NAME} "
    "extends BobLib.Experiments.Standards.VehicleFMI(headless = true); "
    f"end {FMU_NAME};"
)
DEFAULT_TIMEOUT_S = 3600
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
 * fresh solve (see LINEAR_REFINE in BobLib's modelica_fmu_export.py). Returns 1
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
 * INPUT_RAMP in BobLib's modelica_fmu_export.py). */
static void boblibSetInputs(void *instance, double time)
{
  ModelInstance *comp = (ModelInstance *)instance;
  int k;
  for (k = 0; k < NUMBER_OF_REAL_INPUTS; k++)
    setReal(comp, comp->boblib_input_vr[k], comp->boblib_input_start[k]
            + comp->input_real_derivative[k] * (time - comp->boblib_input_time));
}

static void boblibStartInputs(ModelInstance *comp, const fmi2Real *start, fmi2Real time)
{
  CVODE_SOLVER *cvodeData;
  int k, ramp = 0;
  if (comp->solverInfo->solverMethod != S_CVODE || !comp->solverInfo->solverData)
    return;
  for (k = 0; k < NUMBER_OF_REAL_INPUTS; k++)
  {
    comp->boblib_input_start[k] = start[k];
    ramp |= comp->input_real_derivative[k] != 0;
  }
  comp->boblib_input_time = time;
  cvodeData = (CVODE_SOLVER *)comp->solverInfo->solverData;
  cvodeData->boblibInstance = comp;
  cvodeData->boblibSetInputs = ramp ? boblibSetInputs : NULL;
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


@dataclass(frozen=True)
class SourceEdit:
    path: str
    old: str
    new: str


def source_edits(name: str) -> tuple[SourceEdit, ...]:
    """Edits to the sources OpenModelica 1.27.1 writes for FMU ``name``.

    Each must match exactly once, so a changed OpenModelica stops the export
    instead of building an FMU without the edit.
    """
    cvode = "simulation/solver/cvode_solver.c"
    interface = "fmi-export/fmu2_model_interface.c"
    return (
        # Roots below the integration accuracy chatter at a held brake or motor
        # direction threshold. Keep hysteresis at the requested tolerance,
        # scaled by each relation's nominal values in Modelica's runtime.
        SourceEdit(
            "simulation/solver/model_help.c",
            "tolZC = TOL_HYSTERESIS_ZEROCROSSINGS * fmax(relativeTol, MINIMAL_STEP_SIZE);",
            "tolZC = fmax(relativeTol, MINIMAL_STEP_SIZE);",
        ),
        # OpenModelica puts OMC_DISABLE_OPT (no optimization) above the first
        # function in this file, read_simulation_info, but not above
        # read_input_fmu, which sets every variable's name, unit and start
        # value. Optimized, read_input_fmu takes clang more than an hour.
        SourceEdit(
            f"{name}_init_fmu.c",
            f"\n\nvoid {name}_read_input_fmu(MODEL_DATA* modelData)\n",
            f"\n\nOMC_DISABLE_OPT\nvoid {name}_read_input_fmu(MODEL_DATA* modelData)\n",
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
        # fmi2Instantiate and fmi2Reset set CVODE up with the model's default
        # tolerance before fmi2SetupExperiment is called, so the requested
        # tolerance never reached it. Apply it, scaled by each state's nominal
        # value as cvode_solver_initial does, whenever cvode_solver_fmi_step
        # starts or restarts CVODE.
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
            "    if (comp->toleranceDefined && comp->tolerance > 0)\n"
            "    {\n"
            "      long int i;\n"
            "      for (i = 0; i < cvodeData->N; i++)\n"
            "      {\n"
            "        NV_Ith_S(cvodeData->absoluteTolerance, i) = comp->tolerance * fmax(fabs(\n"
            "          getNominalFromScalarIdx(data->simulationInfo, data->modelData,\n"
            "                                  VAR_KIND_STATE, i)), 1e-32);\n"
            "      }\n"
            "      flag = CVodeSVtolerances(cvodeData->cvode_mem, comp->tolerance,\n"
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
        # The zero-crossing hysteresis came from the tolerance in
        # fmi2SetupExperiment even when none was requested (0), which leaves
        # relations with no hysteresis. Use the smaller of the model's step size
        # and tolerance then, as OpenModelica's simulation runtime does. Without
        # hysteresis, the event search below lets solver noise flip the
        # relations of VehicleFMI's motor direction latch back and forth, and a
        # stop-and-go drive fails.
        SourceEdit(
            interface,
            "  setZCtol(comp->tolerance); /* set zero-crossing tolerance */\n",
            "  /* set zero-crossing tolerance */\n"
            "  setZCtol(comp->toleranceDefined && comp->tolerance > 0 ? comp->tolerance\n"
            "           : fmin(comp->fmuData->simulationInfo->stepSize,\n"
            "                  comp->fmuData->simulationInfo->tolerance));\n",
        ),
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
            "          status = fmi2Fatal;\n"
            "          goto doStep_cleanup;\n"
            "        }\n"
            "#else\n",
            "          status = fmi2Fatal;\n"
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
        *input_ramp_edits(),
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
            "  comp->boblib_input_vr = (fmi2ValueReference*)functions->allocateMemory("
            "NUMBER_OF_REAL_INPUTS, sizeof(fmi2ValueReference));\n",
        ),
        SourceEdit(
            interface,
            "#else\n  comp->input_real_derivative = NULL;\n#endif\n",
            "#else\n  comp->input_real_derivative = NULL;\n"
            "  comp->boblib_input_start = NULL;\n"
            "  comp->boblib_input_vr = NULL;\n#endif\n",
        ),
        SourceEdit(
            interface,
            "  freeMemory(comp->input_real_derivative); comp->input_real_derivative = NULL;\n",
            "  freeMemory(comp->input_real_derivative); comp->input_real_derivative = NULL;\n"
            "  freeMemory(comp->boblib_input_start); comp->boblib_input_start = NULL;\n"
            "  freeMemory(comp->boblib_input_vr); comp->boblib_input_vr = NULL;\n",
        ),
        SourceEdit(
            interface,
            "\nfmi2Status fmi2DoStep(fmi2Component c, fmi2Real currentCommunicationPoint,"
            " fmi2Real communicationStepSize, fmi2Boolean noSetFMUStatePriorToCurrentPoint)\n",
            INPUT_RAMP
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
            "  boblibStartInputs(comp, realInputDerivatives, t);\n"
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


def default_package_root() -> Path:
    cwd = Path.cwd()
    candidates = [
        cwd / "BobLib",
        cwd / "_0_Utils/external/BobLib/BobLib",
    ]
    for candidate in candidates:
        if (candidate / "package.mo").is_file():
            return candidate
    raise FileNotFoundError(
        "Could not locate BobLib/package.mo. Pass --package-root explicitly."
    )


def render_mos(package_root: Path, work_dir: Path, name: str, model: str) -> str:
    model_string = model.replace("\\", "\\\\").replace('"', '\\"')
    return f"""
clear();
setCommandLineOptions("{OMC_COMMAND_LINE_OPTIONS}");
setCommandLineOptions("{FMI_COMMAND_LINE_OPTIONS}");
loadModel(Modelica, {{"{MODELICA_VERSION}"}});
loadModel(VehicleInterfaces, {{"{VEHICLE_INTERFACES_VERSION}"}});
loadFile("{package_root.as_posix()}/package.mo");
loadString("{model_string}");
cd("{work_dir.as_posix()}");
writeFile("compiler.txt", getCompiler());
buildModelFMU(
  {name},
  version="2.0",
  fmuType="me_cs",
  fileNamePrefix="{name}",
  platforms=fill("", 0));
getErrorString();
""".strip() + "\n"


def _kill_process_group(process: subprocess.Popen[str]) -> None:
    # macOS reports EPERM when every process left in the group is a zombie.
    with contextlib.suppress(ProcessLookupError, PermissionError):
        os.killpg(process.pid, signal.SIGKILL)


def run_command(command: list[str], *, cwd: Path, timeout_s: int) -> str:
    # In its own session, the command and every job it starts (make, the
    # compilers) share one process group, so a timeout can stop all of them.
    with subprocess.Popen(
        command,
        cwd=cwd,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    ) as process:
        try:
            output, _ = process.communicate(timeout=timeout_s)
        except subprocess.TimeoutExpired as exc:
            _kill_process_group(process)
            try:
                output, _ = process.communicate(timeout=10)
            except subprocess.TimeoutExpired as drain:
                # A process outside the group still holds the pipe.
                process.wait()
                output = drain.output or ""
                if isinstance(output, bytes):
                    output = output.decode("utf-8", errors="replace")
            raise RuntimeError(
                f"{' '.join(command)} timed out after {timeout_s} seconds:\n{output}"
            ) from exc
        except BaseException:
            # For example Ctrl+C, which the new session no longer receives.
            _kill_process_group(process)
            process.wait()
            raise
    if process.returncode != 0:
        raise RuntimeError(f"{' '.join(command)} failed:\n{output}")
    return output


def apply_source_edits(sources: Path, name: str) -> None:
    edits = source_edits(name)
    # OMC 1.27.1 accepts x0 here, but returns the stale working vector x.
    # Models without nonlinear systems omit this runtime source entirely.
    homotopy = "simulation/solver/nonlinearSolverHomotopy.c"
    if (sources / homotopy).is_file():
        old = (
            "        success = NLS_SOLVED;\n"
            "        /* take the solution */\n"
            "        vecCopy(homotopyData->n, homotopyData->x, nlsData->nlsx);\n"
            "        /* reset continous flag */"
        )
        edits += (SourceEdit(homotopy, old, old.replace("homotopyData->x,", "homotopyData->x0,")),)
    if (sources / LAPACK).is_file():
        edits += linear_solver_edits()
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


def zip_fmu(unpacked: Path, fmu_path: Path) -> None:
    # zipfile stores the files that symlinks such as libsundials_cvode.so.5
    # point to. CMake's create_fmu target stores the links themselves, which
    # importers that unzip with Python cannot load.
    fmu_path.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(
        fmu_path, "w", zipfile.ZIP_DEFLATED, strict_timestamps=False
    ) as archive:
        for path in sorted(unpacked.rglob("*")):
            if path.is_file():
                archive.write(path, path.relative_to(unpacked).as_posix())


def export_fmu(
    package_root: Path,
    output_dir: Path,
    *,
    timeout_s: int,
    name: str = FMU_NAME,
    model: str = EXPORT_MODEL,
) -> Path:
    """Export the top-level Modelica class ``name``, defined by ``model``, to output_dir."""
    if os.name == "nt":
        # On Windows, buildModelFMU compiles with OpenModelica's own MSYS
        # toolchain, which this export does not set up.
        raise RuntimeError("The FMU export does not support Windows yet")
    omc = shutil.which("omc")
    if omc is None:
        raise RuntimeError("OpenModelica omc is not installed")
    cmake = shutil.which("cmake")
    if cmake is None:
        raise RuntimeError("CMake is not installed")

    with tempfile.TemporaryDirectory(prefix="boblib_fmu_export_") as raw_dir:
        work_dir = Path(raw_dir)
        mos_path = work_dir / "export.mos"
        mos_path.write_text(render_mos(package_root, work_dir, name, model), encoding="utf-8")
        output = run_command([omc, str(mos_path)], cwd=work_dir, timeout_s=timeout_s)
        # omc exits 0 when a script call fails, so check what it wrote instead.
        source_fmu = work_dir / f"{name}.fmu"
        compiler_file = work_dir / "compiler.txt"
        for path in (source_fmu, compiler_file):
            if not path.is_file():
                raise RuntimeError(f"omc did not write {path}:\n{output}")
        compiler = compiler_file.read_text(encoding="utf-8").strip()

        # OpenModelica writes a source FMU with a CMake project. Configuring it and
        # building its install target puts the binaries into the unpacked FMU;
        # buildModelFMU runs the same two steps on Linux.
        unpacked = work_dir / "unpacked"
        with zipfile.ZipFile(source_fmu) as archive:
            archive.extractall(unpacked)
        flags_file = unpacked / "resources" / f"{name}_flags.json"
        flags = json.loads(flags_file.read_text(encoding="utf-8")) if flags_file.is_file() else {}
        if flags.get("s") != "cvode":
            raise RuntimeError(f"omc did not apply {FMI_COMMAND_LINE_OPTIONS}:\n{output}")
        apply_source_edits(unpacked / "sources", name)
        build_dir = work_dir / "build"
        run_command(
            [
                cmake,
                "-S",
                str(unpacked / "sources"),
                "-B",
                str(build_dir),
                f"-DCMAKE_C_COMPILER={compiler}",
            ],
            cwd=work_dir,
            timeout_s=timeout_s,
        )
        run_command(
            [
                cmake,
                "--build",
                str(build_dir),
                "--parallel",
                str(os.cpu_count() or 1),
                "--target",
                "install",
            ],
            cwd=work_dir,
            timeout_s=timeout_s,
        )
        built_fmu = work_dir / "compiled" / f"{name}.fmu"
        zip_fmu(unpacked, built_fmu)

        output_dir.mkdir(parents=True, exist_ok=True)
        fmu_path = output_dir / f"{name}.fmu"
        shutil.copyfile(built_fmu, fmu_path)
    return fmu_path


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Export BobLib.Experiments.Standards.VehicleFMI as an FMI 2.0 FMU."
    )
    parser.add_argument(
        "--package-root",
        type=Path,
        default=None,
        help="Path to the BobLib package directory containing package.mo.",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path("build"),
        help="Directory that receives VehicleFMI.fmu.",
    )
    parser.add_argument(
        "--timeout-s",
        type=int,
        default=DEFAULT_TIMEOUT_S,
        help="Timeout in seconds for each OpenModelica and CMake step.",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    package_root = args.package_root or default_package_root()
    package_root = package_root.resolve()

    if not (package_root / "package.mo").is_file():
        raise FileNotFoundError(f"package.mo not found under {package_root}")

    fmu_path = export_fmu(package_root, args.output_dir.resolve(), timeout_s=args.timeout_s)
    print(f"Wrote {fmu_path}")


if __name__ == "__main__":
    main()
