#include "acs_single_types.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

int main(void)
{
    ACSSingleParams params;
    ACSSingleState state;
    ACSSingleInfo info;
    ACSSingleOutput output;

    acs_single_default_params(&params);
    acs_single_init_state(&state);

    /* Test initialization. */
    assert(params.dt == 0.05f);
    assert(state.tick == 0U);
    assert(!state.initialized);
    assert(!state.fault);

    printf("PASS: initialization\n");

    /* Synthetic stationary bench measurement. */
    ACSSingleMeasurement meas = {
        .t = 0.0f,
        .h = 0.0f,
        .v = 0.0f,
        .p = 0.0f,
        .accel = 9.80665f,
        .delta_s = 0.0f,
        .motor_cutoff = false,
        .fault = false
    };

    /* Test nominal input. */
    output = acs_single_step(
        &meas, &state, &params, &info);

    assert(output.ok);
    assert(!output.fault);
    assert(output.d_cmd == 0.0f);
    assert(isnan(output.apo_pred));
    assert(state.tick == 1U);
    assert(info.mode == ACS_SINGLE_MODE_TEST);

    printf("PASS: nominal input\n");

    /* Test successive timestamps. */
    meas.t += params.dt;

    output = acs_single_step(
        &meas, &state, &params, &info);

    assert(output.ok);
    assert(state.tick == 2U);

    printf("PASS: successive updates\n");

    /* Test invalid measurement. */
    meas.h = NAN;

    output = acs_single_step(
        &meas, &state, &params, &info);

    assert(!output.ok);
    assert(info.mode == ACS_SINGLE_MODE_BAD_INPUT);
    assert(state.tick == 2U);

    meas.h = 0.0f;

    printf("PASS: invalid measurement\n");

    /* Test nonmonotonic timestamp. */
    meas.t = 0.0f;

    output = acs_single_step(
        &meas, &state, &params, &info);

    assert(!output.ok);
    assert(info.mode == ACS_SINGLE_MODE_BAD_INPUT);

    printf("PASS: nonmonotonic timestamp\n");

    /* Test persistent fault. */
    meas.t = 0.10f;
    meas.fault = true;

    output = acs_single_step(
        &meas, &state, &params, &info);

    assert(output.fault);
    assert(state.fault);
    assert(info.mode == ACS_SINGLE_MODE_FAULT);

    meas.fault = false;

    output = acs_single_step(
        &meas, &state, &params, &info);

    assert(output.fault);
    assert(state.fault);

    printf("PASS: persistent fault\n");

    /* Test state reset. */
    acs_single_init_state(&state);

    assert(!state.fault);
    assert(!state.initialized);
    assert(state.tick == 0U);

    printf("PASS: state reset\n");

    printf("\nAll ACS interface tests passed.\n");

    return 0;
}