#ifndef FIN_HEALTH_H
#define FIN_HEALTH_H

#include <stdint.h>

#include "servo.h"

#define FIN_TOL_DEG          10.0f /* max allowed spread, in fin degrees           */
#define FIN_CONFIRM_MS       100U /* encoder mismatch must last this long          */
#define FIN_TRACK_TIMEOUT_MS 750U /* fins must reach the command within this long  */
                                  /* (measured full sweep under load, plus margin) */

typedef enum {
  FIN_OK = 0,
  FIN_ENCODER_MISMATCH, /* one encoder disagrees: broken link to a fin        */
  FIN_SERVO_MISMATCH,   /* encoders agree but never reach the command:        */
                        /* servo/gearbox slip, stall, or brownout             */
} FinFault;

/* Returns a confirmed fault, or FIN_OK. enc_deg[i] = NAN if stale. */
FinFault fin_check(const float enc_deg[3], float cmd_deg, uint32_t now_ms);

/* Latches the first fault and sends its one response command. */
void fin_respond(FinFault fault, Servo *servo);

/* Latched fault. Anything other than FIN_OK means control is locked out. */
FinFault fin_fault(void);

#endif