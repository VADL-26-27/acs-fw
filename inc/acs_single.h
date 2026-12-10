#ifndef ACS_SINGLE_H_
#define ACS_SINGLE_H_

#include <stdbool.h>
#include <stdint.h>

/* Controller measurements. All physical quantities use SI units. */
typedef struct {
    float t;           /* Monotonic time [s] */
    float h;           /* Altitude AGL [m] */
    float v;           /* Vertical velocity [m/s], up positive */
    float p;           /* Longitudinal angular rate [rad/s] */
    float accel;       /* Longitudinal specific force [m/s^2] */
    float delta_s;     /* Fin position [rad] */
    bool motor_cutoff; /* External flight state indication */
    bool fault;        /* External fault indication */
} ACSSingleMeasurement;

/* Controller output. */
typedef struct {
    float d_cmd;
    float apo_pred;
    bool ok;
    bool fault;
} ACSSingleOutput;

/* Controller status. */
typedef enum {
    ACS_SINGLE_MODE_IDLE = 0,
    ACS_SINGLE_MODE_BAD_INPUT,
    ACS_SINGLE_MODE_FAULT,
    ACS_SINGLE_MODE_TEST,
    ACS_SINGLE_MODE_TRIGGERED,
} ACSSingleMode;

/* Forward declarations. */
typedef struct ACSSingleParams ACSSingleParams;
typedef struct ACSSingleState ACSSingleState;

/* Diagnostic information. */
typedef struct {
    ACSSingleMode mode;
    bool ok;
    bool fault;
} ACSSingleInfo;

/* Initialization. */
void acs_single_init_state(ACSSingleState *state);

void acs_single_default_params(ACSSingleParams *params);

/* Hardware-independent controller interface. */
ACSSingleOutput acs_single_step(
    const ACSSingleMeasurement *meas,
    ACSSingleState *state,
    const ACSSingleParams *params,
    ACSSingleInfo *info
);

#endif /* ACS_SINGLE_H_ */