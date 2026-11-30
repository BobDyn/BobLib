/* Experimental residual-checked chord iterations for OpenModelica 1.27.
 * Linux, dynamic runtime, one simulation instance per worker process.
 * Interposes only the hybrid algebraic solver; integration and event handling
 * remain owned by OpenModelica. Initialization and discrete calls always bypass
 * the cache. A cached matrix is only a predictor, never an acceptance criterion.
 */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef BOBLIB_PROFILE_NLS
#include <time.h>
#endif
#include "simulation_data.h"
#include "simulation/solver/nonlinearSolverHybrd.h"

#define MAX_N 128
/* Include scalar/two-variable closures as well as initialization systems.
 * Unrepresented systems still use the original solver. */
#define CACHE_SLOTS 32
#define RESIDUAL_TOL 1e-12
#define CORRECTION_TOL 1e-11

extern void dgetrf_(int *, int *, double *, int *, int *, int *);
extern void dgetrs_(char *, int *, int *, double *, int *, int *, double *, int *, int *);

typedef struct {
  DATA *data;
  NONLINEAR_SYSTEM_DATA *system;
  int valid;
  double lu[MAX_N * MAX_N];
  double row_scale[MAX_N];
  int pivots[MAX_N];
} MatrixCache;

static _Thread_local MatrixCache caches[CACHE_SLOTS];
static _Thread_local unsigned long hits, misses, builds, events;
static NLS_SOLVER_STATUS (*original_solver)(DATA *, threadData_t *, NONLINEAR_SYSTEM_DATA *);

/* Compile-time instrumentation leaves ordinary accelerator builds untimed.
 * Inclusive buckets overlap: residual and LAPACK time are children of attempts
 * and rebuilds; all those phases are children of solve_total.
 */
enum { P_TOTAL, P_ATTEMPT, P_REBUILD, P_RESIDUAL, P_FACTOR, P_BACKSOLVE,
       P_FALLBACK, P_EVENT, P_BYPASS, P_COUNT };
#ifdef BOBLIB_PROFILE_NLS
static _Thread_local double profile_seconds[P_COUNT];
static _Thread_local unsigned long profile_calls[P_COUNT];
typedef struct {
  int equation, size;
  unsigned long calls;
  double seconds;
} OriginalProfile;
static _Thread_local OriginalProfile original_profiles[128];
static double profile_now(void) {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}
#define PROFILE_START double profile_start = profile_now()
#define PROFILE_END(bucket) do { profile_seconds[bucket] += profile_now() - profile_start; \
  profile_calls[bucket]++; } while (0)
#else
#define PROFILE_START
#define PROFILE_END(bucket)
#endif

static void report(void) {
  fprintf(stderr, "CACHED_NLS hits=%lu misses=%lu rebuilds=%lu event_bypasses=%lu\n",
          hits, misses, builds, events);
#ifdef BOBLIB_PROFILE_NLS
  const char *names[] = {"solve_total", "cached_attempt", "rebuild", "cached_residual",
    "lu_factor", "lu_backsolve", "original_continuous", "original_event_initial",
    "original_other"};
  for (int i = 0; i < P_COUNT; ++i)
    fprintf(stderr, "CACHED_NLS_PROFILE %s calls=%lu seconds=%.9f\n",
            names[i], profile_calls[i], profile_seconds[i]);
  for (int i = 0; i < 128; ++i)
    if (original_profiles[i].calls)
      fprintf(stderr, "CACHED_NLS_SYSTEM equation=%d size=%d calls=%lu seconds=%.9f\n",
              original_profiles[i].equation, original_profiles[i].size,
              original_profiles[i].calls, original_profiles[i].seconds);
#endif
}

/* A failed speculative evaluation must fall back, not unwind the integrator. */
static int residual_impl(DATA *data, threadData_t *threadData,
                    NONLINEAR_SYSTEM_DATA *system, const double *x, double *f) {
  DATA_HYBRD *hybrid = (DATA_HYBRD *)system->solverData;
  RESIDUAL_USERDATA user = {.data = data, .threadData = threadData,
                           .solverData = hybrid->userData->solverData};
  int flag = 1;
  volatile int evaluated = 0;
  for (int i = 0; i < system->size; ++i)
    if (!isfinite(x[i])) return 0;
  MMC_TRY_INTERNAL(simulationJumpBuffer)
    system->residualFunc(&user, x, f, &flag);
    evaluated = 1;
  MMC_CATCH_INTERNAL(simulationJumpBuffer)
  if (!evaluated) return 0;
  for (int i = 0; i < system->size; ++i)
    if (!isfinite(f[i])) return 0;
  return 1;
}

static int residual(DATA *data, threadData_t *threadData, NONLINEAR_SYSTEM_DATA *system, const double *x, double *f) {
  PROFILE_START;
  int result = residual_impl(data, threadData, system, x, f);
  PROFILE_END(P_RESIDUAL);
  return result;
}

static int rebuild_impl(DATA *data, threadData_t *threadData,
                   NONLINEAR_SYSTEM_DATA *system, MatrixCache *cache) {
  double x[MAX_N], f[MAX_N], shifted[MAX_N];
  int n = system->size, info, valid = 0;
  memcpy(x, system->nlsx, n * sizeof(double));
  if (!residual(data, threadData, system, x, f)) goto restore;
  memset(cache->row_scale, 0, n * sizeof(double));
  for (int j = 0; j < n; ++j) {
    double saved = x[j];
    double scale = fmax(1., fmax(fabs(saved), fabs(system->nominal[j])));
    double step = sqrt(DBL_EPSILON) * scale;
    x[j] = saved + step;
    step = x[j] - saved;
    if (!isfinite(step) || step == 0. ||
        !residual(data, threadData, system, x, shifted)) goto restore;
    for (int i = 0; i < n; ++i) {
      double entry = (shifted[i] - f[i]) / step;
      if (!isfinite(entry)) goto restore;
      cache->lu[i + n * j] = entry;
      cache->row_scale[i] += fabs(entry) * scale;
    }
    x[j] = saved;
  }
  for (int i = 0; i < n; ++i) {
    if (!isfinite(cache->row_scale[i])) goto restore;
    cache->row_scale[i] = fmax(cache->row_scale[i], 1.);
  }
  {
    PROFILE_START;
    dgetrf_(&n, &n, cache->lu, &n, cache->pivots, &info);
    PROFILE_END(P_FACTOR);
  }
  builds++;
  valid = info == 0;
restore:
  /* Restore all values assigned by the residual, including a failed column. */
  if (!residual(data, threadData, system, system->nlsx, shifted)) return -1;
  return valid;
}

static int rebuild(DATA *data, threadData_t *threadData, NONLINEAR_SYSTEM_DATA *system, MatrixCache *cache) {
  PROFILE_START;
  int result = rebuild_impl(data, threadData, system, cache);
  PROFILE_END(P_REBUILD);
  return result;
}

static int try_cached_impl(DATA *data, threadData_t *threadData,
                      NONLINEAR_SYSTEM_DATA *system, MatrixCache *cache) {
  int n = system->size;
  double x[MAX_N], f[MAX_N], correction[MAX_N];
  memcpy(x, system->nlsxExtrapolation, n * sizeof(double));
  /* Extra cheap chord steps can avoid a full solve of the coupled block. */
  for (int iteration = 0; iteration < (n < 10 ? 4 : 8); ++iteration) {
    if (!residual(data, threadData, system, x, f)) break;
    memcpy(correction, f, n * sizeof(double));
    char transpose = 'N';
    int rhs_count = 1, info;
    {
      PROFILE_START;
      dgetrs_(&transpose, &n, &rhs_count, cache->lu, &n, cache->pivots,
              correction, &n, &info);
      PROFILE_END(P_BACKSOLVE);
    }
    if (info) break;
    double error = 0., relative_step = 0.;
    int finite = 1;
    for (int i = 0; i < n; ++i) {
      if (!isfinite(correction[i])) { finite = 0; break; }
      double scale = fmax(1., fmax(fabs(x[i]), fabs(system->nominal[i])));
      error = fmax(error, fabs(f[i]) / cache->row_scale[i]);
      relative_step = fmax(relative_step, fabs(correction[i]) / scale);
    }
    if (!finite || !isfinite(error) || !isfinite(relative_step) || relative_step > 10.) break;
    if (error <= RESIDUAL_TOL && relative_step <= CORRECTION_TOL) {
      memcpy(system->nlsx, x, n * sizeof(double));
      return 1;
    }
    for (int i = 0; i < n; ++i) x[i] -= correction[i];
  }
  residual(data, threadData, system, system->nlsx, f);
  return 0;
}

static int try_cached(DATA *data, threadData_t *threadData, NONLINEAR_SYSTEM_DATA *system, MatrixCache *cache) {
  PROFILE_START;
  int result = try_cached_impl(data, threadData, system, cache);
  PROFILE_END(P_ATTEMPT);
  return result;
}

static NLS_SOLVER_STATUS call_original(DATA *data, threadData_t *threadData,
                                       NONLINEAR_SYSTEM_DATA *system, int bucket) {
  (void)bucket;
  PROFILE_START;
  NLS_SOLVER_STATUS result = original_solver(data, threadData, system);
#ifdef BOBLIB_PROFILE_NLS
  double elapsed = profile_now() - profile_start;
  for (int i = 0; i < 128; ++i) {
    OriginalProfile *p = &original_profiles[i];
    if (!p->calls || p->equation == system->equationIndex) {
      p->equation = system->equationIndex;
      p->size = system->size;
      p->calls++;
      p->seconds += elapsed;
      break;
    }
  }
#endif
  PROFILE_END(bucket);
  return result;
}

static NLS_SOLVER_STATUS solve_cached(DATA *data, threadData_t *threadData,
                            NONLINEAR_SYSTEM_DATA *system) {
  if (!original_solver) {
    original_solver = dlsym(RTLD_NEXT, "solveHybrd");
    if (!original_solver) {
      fprintf(stderr, "Cached nonlinear solver requires the dynamic OpenModelica runtime.\n");
      abort();
    }
    atexit(report);
  }
  if (system->size < 1 || system->size > MAX_N || system->strictTearingFunctionCall)
    return call_original(data, threadData, system, P_BYPASS);
  MatrixCache *cache = NULL;
  for (int i = 0; i < CACHE_SLOTS; ++i)
    if (caches[i].system == system && caches[i].data == data) { cache = &caches[i]; break; }
  if (!cache)
    for (int i = 0; i < CACHE_SLOTS; ++i)
      if (!caches[i].system) {
        cache = &caches[i]; cache->system = system; cache->data = data; break;
      }
  if (!cache) return call_original(data, threadData, system, P_BYPASS);
  if (data->simulationInfo->initial || data->simulationInfo->discreteCall) {
    cache->valid = 0;
    events++;
    return call_original(data, threadData, system, P_EVENT);
  }
  if (cache->valid && try_cached(data, threadData, system, cache)) {
    hits++;
    return NLS_SOLVED;
  }
  misses++;
  NLS_SOLVER_STATUS status = call_original(data, threadData, system, P_FALLBACK);
  cache->valid = 0;
  if (status == NLS_SOLVED) {
    int rebuilt = rebuild(data, threadData, system, cache);
    cache->valid = rebuilt > 0;
    /* Never report success with globals left by a speculative evaluation. */
    if (rebuilt < 0) status = call_original(data, threadData, system, P_FALLBACK);
  }
  return status;
}

NLS_SOLVER_STATUS solveHybrd(DATA *data, threadData_t *threadData,
                            NONLINEAR_SYSTEM_DATA *system) {
  PROFILE_START;
  NLS_SOLVER_STATUS result = solve_cached(data, threadData, system);
  PROFILE_END(P_TOTAL);
  return result;
}
