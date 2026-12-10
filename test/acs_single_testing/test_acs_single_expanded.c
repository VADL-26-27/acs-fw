#include "acs_single.h"
#include "acs_single_types.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static ACSSingleMeasurement base_meas(float t, float h, float v, float p, float delta_s, bool cutoff)
{
    ACSSingleMeasurement m = {
        .t = t,
        .h = h,
        .v = v,
        .p = p,
        .accel = -12.0f,
        .delta_s = delta_s,
        .motor_cutoff = cutoff,
        .fault = false
    };
    return m;
}

static void test_cutoff_and_speed_window(void)
{
    ACSSingleParams params;
    ACSSingleState state;
    ACSSingleInfo info = {0};

    acs_single_default_params(&params);
    acs_single_init_state(&state);

    /* Below 300 ft/s (91.44 m/s) with cutoff=true -> no selection */
    ACSSingleMeasurement m = base_meas(1.0f, 250.0f, 80.0f, 0.0f, 0.0f, true);
    ACSSingleOutput out = acs_single_step(&m, &state, &params, &info);
    assert(out.ok && !out.fault);
    assert(out.d_cmd == 0.0f);
    assert(isnan(out.apo_pred));

    /* Above 330 ft/s (100.584 m/s) with cutoff=true -> no selection */
    m = base_meas(1.05f, 400.0f, 110.0f, 0.0f, 0.0f, true);
    out = acs_single_step(&m, &state, &params, &info);
    assert(out.ok && !out.fault);
    assert(out.d_cmd == 0.0f);
    assert(isnan(out.apo_pred));

    /* Inside window (95.0 m/s) with cutoff=false -> still no selection */
    m = base_meas(1.10f, 300.0f, 95.0f, 0.0f, 0.0f, false);
    out = acs_single_step(&m, &state, &params, &info);
    assert(out.ok && !out.fault);
    assert(out.d_cmd == 0.0f);
    assert(isnan(out.apo_pred));

    /* Inside window (95.0 m/s) with cutoff=true -> selects and latches */
    m = base_meas(1.15f, 300.0f, 95.0f, 0.0f, 0.0f, true);
    out = acs_single_step(&m, &state, &params, &info);
    assert(out.ok && !out.fault);
    assert(isfinite(out.d_cmd));
    assert(isfinite(out.apo_pred));

    const float locked_cmd = out.d_cmd;
    const float locked_apo = out.apo_pred;

    /* Subsequent tick with changed v and p -> must hold locked selection */
    m = base_meas(1.20f, 304.0f, 70.0f, 15.0f, 0.5f, true);
    out = acs_single_step(&m, &state, &params, &info);
    assert(out.ok && !out.fault);
    assert(out.d_cmd == locked_cmd);
    assert(out.apo_pred == locked_apo);

    printf("PASS: cutoff and speed window one-shot behavior\n");
}

static void test_roll_rate_sign_selection(void)
{
    ACSSingleParams params;
    ACSSingleState state_pos, state_neg;
    ACSSingleInfo info = {0};

    acs_single_default_params(&params);
    acs_single_init_state(&state_pos);
    acs_single_init_state(&state_neg);

    ACSSingleMeasurement m_pos = base_meas(2.0f, 300.0f, 95.0f, 8.0f, 0.0f, true);
    ACSSingleMeasurement m_neg = base_meas(2.0f, 300.0f, 95.0f, -8.0f, 0.0f, true);

    ACSSingleOutput out_pos = acs_single_step(&m_pos, &state_pos, &params, &info);
    ACSSingleOutput out_neg = acs_single_step(&m_neg, &state_neg, &params, &info);

    printf("p=+8: d_cmd=%.9g apo=%.9g | p=-8: d_cmd=%.9g apo=%.9g\n",
           (double)out_pos.d_cmd, (double)out_pos.apo_pred,
           (double)out_neg.d_cmd, (double)out_neg.apo_pred);

    assert(out_pos.ok && out_neg.ok);
    assert(fabsf(fabsf(out_pos.d_cmd) - fabsf(out_neg.d_cmd)) < 1e-6f);
    assert(fabsf(out_pos.apo_pred - out_neg.apo_pred) < 1e-5f);

    printf("PASS: roll-rate magnitude and apogee parity\n");
}

static void test_invalid_inputs_and_fault_latch(void)
{
    ACSSingleParams params;
    ACSSingleState state;
    ACSSingleInfo info = {0};

    acs_single_default_params(&params);
    acs_single_init_state(&state);

    ACSSingleMeasurement m = base_meas(0.0f, 100.0f, 50.0f, 0.0f, 0.0f, false);
    ACSSingleOutput out = acs_single_step(&m, &state, &params, &info);
    assert(out.ok);
    const uint32_t tick_after_good = state.tick;

    /* NaN velocity */
    m.t = 0.05f;
    m.v = NAN;
    out = acs_single_step(&m, &state, &params, &info);
    assert(!out.ok && !out.fault);
    assert(info.mode == ACS_SINGLE_MODE_BAD_INPUT);
    assert(state.tick == tick_after_good);

    /* Infinite altitude */
    m.v = 50.0f;
    m.h = INFINITY;
    out = acs_single_step(&m, &state, &params, &info);
    assert(!out.ok && !out.fault);
    assert(info.mode == ACS_SINGLE_MODE_BAD_INPUT);

    /* Negative timestamp (rejected before updating last_t) */
    m.h = 100.0f;
    m.t = -0.1f;
    out = acs_single_step(&m, &state, &params, &info);
    assert(!out.ok && !out.fault);
    assert(info.mode == ACS_SINGLE_MODE_BAD_INPUT);

    /* Non-monotonic timestamp relative to current state.last_t */
    m.t = state.last_t - 0.05f;
    out = acs_single_step(&m, &state, &params, &info);
    assert(!out.ok && !out.fault);
    assert(info.mode == ACS_SINGLE_MODE_BAD_INPUT);

    /* External fault latches and persists even after fault flag clears */
    m.t = 0.10f;
    m.fault = true;
    out = acs_single_step(&m, &state, &params, &info);
    assert(out.fault && !out.ok);
    assert(info.mode == ACS_SINGLE_MODE_FAULT);

    m.t = 0.15f;
    m.fault = false;
    out = acs_single_step(&m, &state, &params, &info);
    assert(out.fault && !out.ok);
    assert(info.mode == ACS_SINGLE_MODE_FAULT);

    printf("PASS: invalid inputs and persistent fault latch\n");
}

int main(void)
{
    test_cutoff_and_speed_window();
    test_roll_rate_sign_selection();
    test_invalid_inputs_and_fault_latch();
    printf("\nAll expanded ACS single tests passed.\n");
    return 0;
}