#include "acs_single_types.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

void acs_single_init_state(ACSSingleState *state)
{
    if (state == NULL)
        return;

    memset(state, 0, sizeof(*state));
}

void acs_single_default_params(ACSSingleParams *params)
{
    if (params == NULL)
        return;

    memset(params, 0, sizeof(*params));

    params->dt = 0.05f;
}

static bool valid_measurement(const ACSSingleMeasurement *m)
{
    return m != NULL &&
           isfinite(m->t) &&
           isfinite(m->h) &&
           isfinite(m->v) &&
           isfinite(m->p) &&
           isfinite(m->accel) &&
           isfinite(m->delta_s) &&
           m->t >= 0.0f;
}

static ACSSingleOutput make_output(
    ACSSingleMode mode,
    bool ok,
    bool fault,
    ACSSingleInfo *info)
{
    ACSSingleOutput output = {
        .d_cmd = 0.0f,
        .apo_pred = NAN,
        .ok = ok,
        .fault = fault
    };

    if (info != NULL) {
        info->mode = mode;
        info->ok = ok;
        info->fault = fault;
    }

    return output;
}

ACSSingleOutput acs_single_step(
    const ACSSingleMeasurement *meas,
    ACSSingleState *state,
    const ACSSingleParams *params,
    ACSSingleInfo *info)
{
    if (state == NULL || params == NULL) {
        return make_output(
            ACS_SINGLE_MODE_BAD_INPUT, false, false, info);
    }

    /* Persistent fault latch. */
    if (meas != NULL && meas->fault)
        state->fault = true;

    if (state->fault) {
        return make_output(
            ACS_SINGLE_MODE_FAULT, false, true, info);
    }

    /* Validate inputs. */
    if (!valid_measurement(meas) ||
        !isfinite(params->dt) ||
        params->dt <= 0.0f) {
        return make_output(
            ACS_SINGLE_MODE_BAD_INPUT, false, false, info);
    }

    /* Verify monotonic timestamps. */
    if (state->initialized && meas->t < state->last_t) {
        return make_output(
            ACS_SINGLE_MODE_BAD_INPUT, false, false, info);
    }

    /* Update persistent state. */
    state->initialized = true;
    state->last_t = meas->t;
    state->tick++;

    /* Inert bench-test output. */
    return make_output(
        ACS_SINGLE_MODE_TEST, true, false, info);
}