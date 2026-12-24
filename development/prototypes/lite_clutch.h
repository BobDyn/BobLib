/* Clutch active set of the LiteDirect driver.
 *
 * Include after `mode`, `cache_valid`, `evaluate`, `bob_read`, NX, CLUTCH_STATE,
 * TORQUE_INDEX and STATIC_INDEX are defined.
 */

/* A stuck clutch holds a torque up to 0.1% above its static capacity. Without
   this band, a torque that ends just above the capacity makes the clutch stick
   and slip again and again at speeds below the solver tolerance. */
#define CLUTCH_BAND 1e-3
/* It also holds this torque in N m without any capacity. The margin of a clutch
   at rest is then positive, so CVODE sees it cross zero when the torque ramps up
   inside a step. CVODE finds no crossing that starts at exactly zero. */
#define CLUTCH_HOLD 1e-6

/* How much more torque a stuck clutch can hold. Call evaluate first. */
static double clutch_margin(void) {
  return (1 + CLUTCH_BAND)*bob_read(STATIC_INDEX, 0) + CLUTCH_HOLD - fabs(bob_read(TORQUE_INDEX, 0));
}

/* Choose the clutch state at zero slip. The clutch may stick only while the
   torque that holds it is within its static capacity. Above it, the clutch
   slides on in the direction of that torque, as in the MSL Clutch. The event
   function for a stuck clutch cannot find this case, because the margin starts
   at or below zero and never crosses it. */
static int settle_clutch(double t, double *x) {
  double rate[NX];
  x[CLUTCH_STATE] = 0;
  mode = 0;
  cache_valid = 0;
  if (evaluate(t, x, rate)) return -1;
  if (clutch_margin() <= 0) {
    mode = bob_read(TORQUE_INDEX, 0) >= 0 ? 1 : -1;
    cache_valid = 0;
  }
  return 0;
}
