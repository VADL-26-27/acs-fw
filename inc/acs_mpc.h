#ifndef ACS_MPC_H_
#define ACS_MPC_H_

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float t;          /* Monotonic time [s] */
    float h;          /* Altitude AGL [m] */
    float v;          /* Vertical velocity [m/s] */
    float p;          /* Roll rate [rad/s] */
    float delta_s;    /* Measured fin angle [rad] */
    float c;          /* Drag correction factor [-] */
} ACSMeasurement;

typedef struct {
    float d_cmd;
    float apo_pred;
    bool ok;
    bool fault;
} ACSOutput;

typedef enum {
    ACS_MODE_MPC,
    ACS_MODE_MPC_UNREACHABLE,
    ACS_MODE_SKIP_STOWED,
    ACS_MODE_BAD_INPUT,
    ACS_MODE_SOLVE_FAIL,
    ACS_MODE_FAULT
} ACSMode;

typedef struct ACSParams ACSParams;
typedef struct ACSState ACSState;

/* Diagnostics for offline reference comparison. */
typedef struct ACSInfo {
    ACSMode mode;
    bool ok;
    float cost;
    uint32_t iters;
    float apo_stowed;
    float apo_full;
    float s;
    float z[6];
    float lambda;
    uint32_t fails;
    bool fault;
} ACSInfo;

void acs_mpc_init_state(ACSState *state);

void acs_mpc_default_params(ACSParams *params);

ACSOutput acs_mpc_step(
    const ACSMeasurement *meas,
    ACSState *state,
    const ACSParams *params,
    ACSInfo *info
);

#endif /* ACS_MPC_H_ */
