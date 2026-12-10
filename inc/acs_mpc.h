#ifndef ACS_MPC_H_
#define ACS_MPC_H_

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    double t;          /* Monotonic time [s] */
    double h;          /* Altitude AGL [m] */
    double v;          /* Vertical velocity [m/s] */
    double p;          /* Roll rate [rad/s] */
    double delta_s;    /* Measured fin angle [rad] */
    double c;          /* Drag correction factor [-] */
} ACSMeasurement;

typedef struct {
    double d_cmd;
    double apo_pred;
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
    double cost;
    uint32_t iters;
    double apo_stowed;
    double apo_full;
    double s;
    double z[6];
    double lambda;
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
