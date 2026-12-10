#include "acs_single_types.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/* CD_velo_chart.csv grid: angles [rad] (0, 30, 45, 60, 75, 90 deg) and speeds [m/s] */
static const float kTableAng[6] = {
    0.0f,
    0.5235988f,
    0.7853982f,
    1.0471976f,
    1.3089969f,
    1.5707964f
};

static const float kTableVel[10] = {
    15.24f, 30.48f, 45.72f, 60.96f, 76.20f,
    91.44f, 106.68f, 121.92f, 137.16f, 152.40f
};

static const float kTableCd[6][10] = {
    {0.48455f, 0.47457f, 0.46950f, 0.46587f, 0.46318f, 0.46102f, 0.45916f, 0.45763f, 0.45640f, 0.45521f},
    {0.99423f, 0.98541f, 0.98119f, 0.97854f, 0.97647f, 0.97490f, 0.97387f, 0.97281f, 0.97186f, 0.97125f},
    {1.42630f, 1.42070f, 1.41790f, 1.41590f, 1.41440f, 1.41340f, 1.41240f, 1.41140f, 1.41090f, 1.41030f},
    {1.85490f, 1.85720f, 1.85750f, 1.85720f, 1.85660f, 1.85610f, 1.85570f, 1.85530f, 1.85490f, 1.85450f},
    {2.13810f, 2.13930f, 2.13970f, 2.13950f, 2.13920f, 2.13890f, 2.13870f, 2.13840f, 2.13810f, 2.13790f},
    {2.18350f, 2.18680f, 2.18750f, 2.18740f, 2.18710f, 2.18670f, 2.18650f, 2.18630f, 2.18610f, 2.18590f}
};

/* Vehicle & servo defaults (acs_parameters.m, constant_density.m, run_full_flight.m) */
#define ACS_FT_TO_M         0.3048f
#define ACS_GRAVITY         9.80665f
#define ACS_DRY_MASS        (37.48f * 0.453592f)
#define ACS_DIAMETER        (6.158f / 39.3701f)
#define ACS_REF_AREA        (0.7853981633974483f * ACS_DIAMETER * ACS_DIAMETER)
#define ACS_RHO             1.225f
#define ACS_DMAX            1.57079637f /* 90 deg in rad */
#define ACS_TAU             0.04f
#define ACS_RATE_MAX        5.6f
#define ACS_P_DB0           6.2831853f
#define ACS_S_DEFAULT       1.0f
#define ACS_DEPLOY_V_MIN    (270.0f * ACS_FT_TO_M)
#define ACS_DEPLOY_V_MAX    (330.0f * ACS_FT_TO_M)
#define ACS_TARGET_APOGEE   (1400.0f * ACS_FT_TO_M)

static bool s_selected = false;
static float s_selected_cmd = 0.0f;
static float s_selected_apo = NAN;

static float clampf(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static float lookup_cd(float fin_angle, float v)
{
    const float angle = fabsf(fin_angle);

    uint32_t row = 0U;
    for (uint32_t i = 0U; i + 1U < 6U; ++i) {
        const float mid = 0.5f * (kTableAng[i] + kTableAng[i + 1U]);
        if (angle > mid)
            row = i + 1U;
        else
            break;
    }

    const float vc = clampf(v, kTableVel[0], kTableVel[9]);
    uint32_t k_lo = 0U;
    for (uint32_t i = 1U; i + 1U < 10U; ++i) {
        if (vc >= kTableVel[i])
            k_lo = i;
        else
            break;
    }
    const uint32_t k_hi = k_lo + 1U;
    const float frac = (vc - kTableVel[k_lo]) / (kTableVel[k_hi] - kTableVel[k_lo]);
    return (1.0f - frac) * kTableCd[row][k_lo] + frac * kTableCd[row][k_hi];
}

typedef struct {
    float h;
    float v;
    float delta;
} RK4Vec3;

static RK4Vec3 rk4_deriv(RK4Vec3 s, float cmd)
{
    const float cd = lookup_cd(s.delta, fabsf(s.v));
    const float drag = 0.5f * ACS_RHO * ACS_REF_AREA * cd * s.v * fabsf(s.v);
    const float rate = clampf((cmd - s.delta) / ACS_TAU, -ACS_RATE_MAX, ACS_RATE_MAX);
    RK4Vec3 ds = {
        .h = s.v,
        .v = -ACS_GRAVITY - (drag / ACS_DRY_MASS),
        .delta = rate
    };
    return ds;
}

static RK4Vec3 rk4_step(RK4Vec3 s, float step_s, float cmd)
{
    const float half = 0.5f * step_s;
    const float sixth = step_s / 6.0f;

    const RK4Vec3 k1 = rk4_deriv(s, cmd);
    const RK4Vec3 s2 = { s.h + half * k1.h, s.v + half * k1.v, s.delta + half * k1.delta };
    const RK4Vec3 k2 = rk4_deriv(s2, cmd);
    const RK4Vec3 s3 = { s.h + half * k2.h, s.v + half * k2.v, s.delta + half * k2.delta };
    const RK4Vec3 k3 = rk4_deriv(s3, cmd);
    const RK4Vec3 s4 = { s.h + step_s * k3.h, s.v + step_s * k3.v, s.delta + step_s * k3.delta };
    const RK4Vec3 k4 = rk4_deriv(s4, cmd);

    RK4Vec3 next = {
        .h = s.h + sixth * (k1.h + 2.0f * k2.h + 2.0f * k3.h + k4.h),
        .v = s.v + sixth * (k1.v + 2.0f * k2.v + 2.0f * k3.v + k4.v),
        .delta = s.delta + sixth * (k1.delta + 2.0f * k2.delta + 2.0f * k3.delta + k4.delta)
    };
    return next;
}

static float rk4_apogee(float h0, float v0, float delta0, float cmd)
{
    const float dt = 0.01f;
    RK4Vec3 cur = { .h = h0, .v = v0, .delta = delta0 };
    if (cur.v <= 0.0f)
        return cur.h;

    const uint32_t max_steps = (uint32_t)ceilf(cur.v / (ACS_GRAVITY * dt)) + 1U;
    for (uint32_t step = 0U; step < max_steps; ++step) {
        const RK4Vec3 next = rk4_step(cur, dt, cmd);
        if (next.v <= 0.0f) {
            float lo = 0.0f;
            float hi = dt;
            for (uint32_t iter = 0U; iter < 14U; ++iter) {
                const float mid = 0.5f * (lo + hi);
                if (rk4_step(cur, mid, cmd).v > 0.0f)
                    lo = mid;
                else
                    hi = mid;
            }
            return rk4_step(cur, 0.5f * (lo + hi), cmd).h;
        }
        cur = next;
    }
    return cur.h;
}

static void choose_one_shot_angle(const ACSSingleMeasurement *m, float *out_cmd, float *out_apo)
{
    float sign = ACS_S_DEFAULT;
    if (m->p > ACS_P_DB0)
        sign = -1.0f;
    else if (m->p < -ACS_P_DB0)
        sign = 1.0f;

    float best_mag = 0.0f;
    float best_apo = NAN;
    float best_err = INFINITY;

    for (uint32_t i = 0U; i < 6U; ++i) {
        const float mag = kTableAng[i];
        if (mag > ACS_DMAX)
            continue;

        const float cmd = sign * mag;
        const float apo = rk4_apogee(m->h, m->v, m->delta_s, cmd);
        const float err = fabsf(apo - ACS_TARGET_APOGEE);

        if (err < best_err) {
            best_err = err;
            best_mag = mag;
            best_apo = apo;
        }
    }

    *out_cmd = (best_mag == 0.0f) ? 0.0f : clampf(sign * best_mag, -ACS_DMAX, ACS_DMAX);
    *out_apo = best_apo;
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
    float d_cmd,
    float apo_pred,
    ACSSingleMode mode,
    bool ok,
    bool fault,
    ACSSingleInfo *info)
{
    ACSSingleOutput output = {
        .d_cmd = d_cmd,
        .apo_pred = apo_pred,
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

void acs_single_init_state(ACSSingleState *state)
{
    s_selected = false;
    s_selected_cmd = 0.0f;
    s_selected_apo = NAN;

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

ACSSingleOutput acs_single_step(
    const ACSSingleMeasurement *meas,
    ACSSingleState *state,
    const ACSSingleParams *params,
    ACSSingleInfo *info)
{
    if (state == NULL || params == NULL) {
        return make_output(0.0f, NAN, ACS_SINGLE_MODE_BAD_INPUT, false, false, info);
    }

    if (meas != NULL && meas->fault)
        state->fault = true;

    if (state->fault) {
        return make_output(
            s_selected ? s_selected_cmd : 0.0f,
            s_selected ? s_selected_apo : NAN,
            ACS_SINGLE_MODE_FAULT, false, true, info);
    }

    if (!valid_measurement(meas) || !isfinite(params->dt) || params->dt <= 0.0f) {
        return make_output(0.0f, NAN, ACS_SINGLE_MODE_BAD_INPUT, false, false, info);
    }

    if (state->initialized && meas->t < state->last_t) {
        return make_output(0.0f, NAN, ACS_SINGLE_MODE_BAD_INPUT, false, false, info);
    }

    state->initialized = true;
    state->last_t = meas->t;
    state->tick++;

    if (!s_selected &&
        meas->motor_cutoff &&
        meas->v >= ACS_DEPLOY_V_MIN &&
        meas->v <= ACS_DEPLOY_V_MAX) {
        choose_one_shot_angle(meas, &s_selected_cmd, &s_selected_apo);
        s_selected = true;
    }

    if (s_selected) {
        return make_output(s_selected_cmd, s_selected_apo, ACS_SINGLE_MODE_TRIGGERED, true, false, info);
    }

    return make_output(0.0f, NAN, ACS_SINGLE_MODE_IDLE, true, false, info);
}
