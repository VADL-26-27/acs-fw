#include "fin_health.h"

#include <math.h>

static FinFault latched = FIN_OK;
static FinFault pending = FIN_OK;
static uint32_t pending_since;
static float last_cmd = NAN;

FinFault fin_check(const float e[3], float cmd_deg, uint32_t now_ms) {
  if (latched != FIN_OK)
    return latched;
  if (!isfinite(e[0]) || !isfinite(e[1]) || !isfinite(e[2]))
    return FIN_OK; /* don't judge on stale data */

  float lo = fminf(fminf(e[0], e[1]), e[2]);
  float hi = fmaxf(fmaxf(e[0], e[1]), e[2]);

  FinFault seen = FIN_OK;
  if (hi - lo > FIN_TOL_DEG)
    seen = FIN_ENCODER_MISMATCH;
  else if (fabsf(0.5f * (lo + hi) - cmd_deg) > FIN_TOL_DEG)
    seen = FIN_SERVO_MISMATCH;

  /* Restart the clock when the mismatch type or the command changes. */
  if (seen != pending || cmd_deg != last_cmd) {
    pending = seen;
    last_cmd = cmd_deg;
    pending_since = now_ms;
    return FIN_OK;
  }

  uint32_t need = (seen == FIN_ENCODER_MISMATCH) ? FIN_CONFIRM_MS
                                                 : FIN_TRACK_TIMEOUT_MS;
  if (seen == FIN_OK || (uint32_t)(now_ms - pending_since) < need)
    return FIN_OK;
  return seen;
}

void fin_respond(FinFault fault, Servo *servo) {
  if (latched != FIN_OK || fault == FIN_OK)
    return;
  latched = fault;
  if (fault == FIN_ENCODER_MISMATCH)
    (void)servo_set_output_angle(servo, 0.0f); /* retract */
  /* FIN_SERVO_MISMATCH: the servo can't move the fins; send nothing. */
}

FinFault fin_fault(void) { return latched; }