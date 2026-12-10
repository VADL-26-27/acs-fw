#include "acs_single.h"
#include "acs_single_types.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

int main(void)
{
    ACSSingleParams params;
    ACSSingleState state;
    ACSSingleInfo info = {0};
    ACSSingleOutput out = {0};

    acs_single_default_params(&params);
    acs_single_init_state(&state);

    ACSSingleMeasurement meas = {
        .t = 2.50f,
        .h = 300.0f,
        .v = 95.0f,
        .p = 0.0f,
        .accel = -12.0f,
        .delta_s = 0.0f,
        .motor_cutoff = false,
        .fault = false
    };

    /* Pre-cutoff coast tick: should not select yet */
    out = acs_single_step(&meas, &state, &params, &info);
    assert(out.ok && !out.fault);
    assert(out.d_cmd == 0.0f);
    assert(isnan(out.apo_pred));

    /* Cutoff + in-window speed tick: selects angle */
    meas.t = 2.55f;
    meas.motor_cutoff = true;
    out = acs_single_step(&meas, &state, &params, &info);
    assert(out.ok && !out.fault);
    assert(isfinite(out.d_cmd));
    assert(isfinite(out.apo_pred));

    const float chosen_cmd = out.d_cmd;
    const float chosen_apo = out.apo_pred;

    /* Next tick: holds selected command */
    meas.t = 2.60f;
    meas.v = 93.8f;
    out = acs_single_step(&meas, &state, &params, &info);
    assert(out.ok && !out.fault);
    assert(out.d_cmd == chosen_cmd);
    assert(out.apo_pred == chosen_apo);

    printf("d_cmd %.9g\n", (double)out.d_cmd);
    printf("apo_pred %.9g\n", (double)out.apo_pred);
    printf("out_ok %d\n", (int)out.ok);
    printf("out_fault %d\n", (int)out.fault);
    printf("mode %d\n", (int)info.mode);
    printf("info_ok %d\n", (int)info.ok);
    printf("info_fault %d\n", (int)info.fault);

    return 0;
}