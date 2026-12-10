/* C port of acs_mpc_step.m (+ acs_model.air_density / drag_coefficient / placeholder_drag_table).
 * C99, no dynamic allocation, no recursion, all loops statically bounded.
 *
 * Not ported (per the requested interface): CSV logging, meas.case_id, acs_controller.m wrapper logic,
 * CSV drag-table loading (use acs_mpc_set_drag_table instead).
 *
 * NaN semantics: MATLAB min/max ignore NaN; fmin/fmax do the same, so they are used wherever the
 * MATLAB code uses min/max. */

#include "acs_mpc_types.h"
#ifndef ACS_USE_PLACEHOLDER_TABLE
#include "acs_mpc_cd_table.h"   /* generated CFD drag table (test/gen_cd_table_header.py) */
#endif
#include <math.h>
#include <string.h>

#define ACS_PI 3.14159265358979323846

/* ------------------------------------------------------------------------------------------------ */
/* acs_model                                                                                        */
/* ------------------------------------------------------------------------------------------------ */
static double air_density(double h, const ACSParams *P)
{
    double pressure    = 101325.0 * pow(1.0 - 0.0065 * (h + P->h_launch) / P->T0, 5.255);
    double temperature = P->T0 - 0.0065 * h;
    return pressure / (287.058 * temperature);
}

/* Grid lines just below/above x (0-based) and fractional position; clamped to the axis. */
static void bracket(const double *ax, uint32_t n, double x, uint32_t *lo, uint32_t *hi, double *frac)
{
    if (n == 1) { *lo = 0; *hi = 0; *frac = 0.0; return; }
    x = fmin(fmax(x, ax[0]), ax[n - 1]);
    uint32_t k = 0;
    for (uint32_t i = 1; i + 1 < n; i++) {
        if (x >= ax[i]) k++;
    }
    *lo = k;  *hi = k + 1;
    *frac = (x - ax[*lo]) / (ax[*hi] - ax[*lo]);
}

static double drag_coefficient(double fin_angle, double v, const ACSDragTable *T)
{
    uint32_t rl, rh, cl, ch;
    double af, vf;
    bracket(T->ang, T->n_ang, fabs(fin_angle), &rl, &rh, &af);
    bracket(T->vel, T->n_vel, v, &cl, &ch, &vf);
    double lo = (1.0 - vf) * T->cd[rl][cl] + vf * T->cd[rl][ch];
    double hi = (1.0 - vf) * T->cd[rh][cl] + vf * T->cd[rh][ch];
    return (1.0 - af) * lo + af * hi;
}

#ifndef ACS_USE_PLACEHOLDER_TABLE
#if ACS_CD_NANG > ACS_LUT_MAX_ANG || ACS_CD_NVEL > ACS_LUT_MAX_VEL
#error "CFD drag table larger than ACS_LUT_MAX_ANG / ACS_LUT_MAX_VEL"
#endif

/* The CFD table compiled in from acs_mpc_cd_table.h. Angle conversion matches acs_model.load_drag_table. */
static void cfd_drag_table(ACSDragTable *T)
{
    memset(T, 0, sizeof *T);
    T->n_ang = ACS_CD_NANG;  T->n_vel = ACS_CD_NVEL;
    for (uint32_t i = 0; i < T->n_ang; i++) {
        T->ang[i] = acs_cd_ang_deg[i] * ACS_PI / 180.0;
        for (uint32_t j = 0; j < T->n_vel; j++) T->cd[i][j] = acs_cd_table[i][j];
    }
    for (uint32_t j = 0; j < T->n_vel; j++) T->vel[j] = acs_cd_vel[j];
}
#endif /* !ACS_USE_PLACEHOLDER_TABLE */

#ifdef ACS_USE_PLACEHOLDER_TABLE   /* build with -DACS_USE_PLACEHOLDER_TABLE to get the old placeholder */
static void placeholder_drag_table(ACSDragTable *T, double A)
{
    const double in_to_m = 1.0 / 39.3701;
    double fin_area = (3.65 * in_to_m) * (4.24 * in_to_m);
    double aspect   = 2.0 * (4.24 * in_to_m) / (3.65 * in_to_m);
    double beta     = sqrt(1.0 - 0.4 * 0.4);
    double cn_slope = 2.0 * ACS_PI * aspect / (2.0 + sqrt(4.0 + (beta * aspect) * (beta * aspect)));
    double cn_max   = 1.28;

    memset(T, 0, sizeof *T);
    T->n_ang = 19;  T->n_vel = 17;
    for (uint32_t j = 0; j < T->n_vel; j++) T->vel[j] = 10.0 * (double)j;
    for (uint32_t i = 0; i < T->n_ang; i++) {
        double a  = (double)i * (5.0 * ACS_PI / 180.0);
        double cd = 0.391 + 3.0 * fin_area * cn_max * tanh(cn_slope * a / cn_max) * sin(a) / A;
        T->ang[i] = a;
        for (uint32_t j = 0; j < T->n_vel; j++) T->cd[i][j] = cd;
    }
}
#endif

bool acs_mpc_set_drag_table(ACSParams *params, uint32_t n_ang, const double *ang_rad,
                            uint32_t n_vel, const double *vel, const double *cd)
{
    if (!params || !ang_rad || !vel || !cd) return false;
    if (n_ang < 2 || n_ang > ACS_LUT_MAX_ANG || n_vel < 1 || n_vel > ACS_LUT_MAX_VEL) return false;
    if (ang_rad[0] != 0.0) return false;
    for (uint32_t i = 0; i < n_ang; i++) {
        if (!isfinite(ang_rad[i]) || (i > 0 && ang_rad[i] <= ang_rad[i - 1])) return false;
    }
    for (uint32_t j = 0; j < n_vel; j++) {
        if (!isfinite(vel[j]) || (j > 0 && vel[j] <= vel[j - 1])) return false;
    }
    for (uint32_t k = 0; k < n_ang * n_vel; k++) {
        if (!isfinite(cd[k]) || cd[k] <= 0.0) return false;
    }
    ACSDragTable *T = &params->lut;
    memset(T, 0, sizeof *T);
    T->n_ang = n_ang;  T->n_vel = n_vel;
    memcpy(T->ang, ang_rad, n_ang * sizeof(double));
    memcpy(T->vel, vel, n_vel * sizeof(double));
    for (uint32_t i = 0; i < n_ang; i++)
        for (uint32_t j = 0; j < n_vel; j++) T->cd[i][j] = cd[i * n_vel + j];
    return true;
}

/* ------------------------------------------------------------------------------------------------ */
/* Prediction model                                                                                 */
/* ------------------------------------------------------------------------------------------------ */
typedef struct { double h, v, ds, d_prev, s, c; } Ctx;

static void fmodel(const double X[3], double d_cmd, double c, const ACSParams *P, double Xd[3])
{
    double q  = 0.5 * air_density(X[0], P) * X[1] * X[1];
    Xd[0] = X[1];
    Xd[1] = -P->g - q * P->A * c * drag_coefficient(X[2], X[1], &P->lut) / P->m;
    Xd[2] = (d_cmd - X[2]) / P->tau;
}

/* Apogee holding fin angle d: h + int_0^v w/(g + k w^2) dw, 24 midpoint steps [E22]. */
static double apogee_hold(double h, double v, double d, double c, const ACSParams *P)
{
    const int n = 24;
    double v0 = fmax(v, 1.0);
    double dw = v0 / n;
    double hh = h;
    for (int j = 0; j < n; j++) {
        double w  = v0 - j * dw;
        double k1 = air_density(hh, P) * c * drag_coefficient(d, w, &P->lut) * P->A / (2.0 * P->m);
        double f1 = w / (P->g + k1 * w * w);
        double hm = hh + 0.5 * dw * f1;
        double wm = w - 0.5 * dw;
        double k2 = air_density(hm, P) * c * drag_coefficient(d, wm, &P->lut) * P->A / (2.0 * P->m);
        hh = hh + dw * wm / (P->g + k2 * wm * wm);
    }
    return hh;
}

/* One candidate plan z (ACS_NB blocks). R has N+1 residuals, U the N commands. */
static void rollout(const double z[ACS_NB], const Ctx *ctx, const ACSParams *P,
                    double R[ACS_N + 1], double U[ACS_N], double *h_apo)
{
    const double dt = P->dt, rdt = P->rate_max * dt;
    const double sq_dd = sqrt(P->w_dd);
    double X[3] = { ctx->h, ctx->v, ctx->ds };
    double d_prev = ctx->d_prev;

    for (int k = 0; k < ACS_N; k++) {
        double d = fmin(fmax(ctx->s * z[P->bidx[k]], d_prev - rdt), d_prev + rdt);
        U[k] = d;
        R[k] = sq_dd * (d - d_prev);

        double k1[3], k2[3], k3[3], k4[3], T[3];
        fmodel(X, d, ctx->c, P, k1);
        for (int i = 0; i < 3; i++) T[i] = X[i] + 0.5 * dt * k1[i];
        fmodel(T, d, ctx->c, P, k2);
        for (int i = 0; i < 3; i++) T[i] = X[i] + 0.5 * dt * k2[i];
        fmodel(T, d, ctx->c, P, k3);
        for (int i = 0; i < 3; i++) T[i] = X[i] + dt * k3[i];
        fmodel(T, d, ctx->c, P, k4);
        for (int i = 0; i < 3; i++) X[i] += dt / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
        d_prev = d;
    }
    *h_apo = apogee_hold(X[0], X[1], d_prev, ctx->c, P);
    R[ACS_N] = sqrt(P->w_apo) * (*h_apo - P->h_tgt);
}

static double sumsq(const double *r, int n)
{
    double s = 0.0;
    for (int i = 0; i < n; i++) s += r[i] * r[i];
    return s;
}

/* Solve A x = b (n = ACS_NB) by Gaussian elimination with partial pivoting. A, b are destroyed. */
static void solve6(double A[ACS_NB][ACS_NB], double b[ACS_NB], double x[ACS_NB])
{
    for (int c = 0; c < ACS_NB; c++) {
        int p = c;
        for (int r = c + 1; r < ACS_NB; r++)
            if (fabs(A[r][c]) > fabs(A[p][c])) p = r;
        if (p != c) {
            for (int k = 0; k < ACS_NB; k++) { double t = A[c][k]; A[c][k] = A[p][k]; A[p][k] = t; }
            double t = b[c]; b[c] = b[p]; b[p] = t;
        }
        for (int r = c + 1; r < ACS_NB; r++) {
            double f = A[r][c] / A[c][c];
            for (int k = c; k < ACS_NB; k++) A[r][k] -= f * A[c][k];
            b[r] -= f * b[c];
        }
    }
    for (int r = ACS_NB - 1; r >= 0; r--) {
        double s = b[r];
        for (int k = r + 1; k < ACS_NB; k++) s -= A[r][k] * x[k];
        x[r] = s / A[r][r];
    }
}

/* ------------------------------------------------------------------------------------------------ */
/* State / params                                                                                   */
/* ------------------------------------------------------------------------------------------------ */
void acs_mpc_init_state(ACSState *state)
{
    memset(state, 0, sizeof *state);
    state->lam = 0.1;
    state->s   = NAN;
    state->t_s = -INFINITY;
}

void acs_mpc_default_params(ACSParams *P)
{
    const double ft = 0.3048, in = 1.0 / 39.3701;
    memset(P, 0, sizeof *P);
    P->g        = 9.80665;
    P->h_tgt    = 4250.0 * ft;
    P->h_launch = 650.0 * ft;
    P->T0       = 24.0 + 273.15;
    P->m        = 37.48 * 0.453592;
    P->d        = 6.158 * in;
    P->A        = ACS_PI / 4.0 * P->d * P->d;
    P->dmax     = 90.0 * (ACS_PI / 180.0);
    P->tau      = 0.04;
    P->rate_max = 5.6;
    P->dt       = 0.05;
    {
        static const uint32_t blocks[ACS_NB] = {1, 1, 2, 4, 4, 8};
        uint32_t k = 0;
        for (uint32_t b = 0; b < ACS_NB; b++) {
            P->blocks[b] = blocks[b];
            for (uint32_t i = 0; i < blocks[b]; i++) P->bidx[k++] = b;
        }
    }
    P->max_iter = 8;
    P->w_apo    = 1.0;
    P->w_dd     = 3.0;
    P->p_db0    = 2.0 * ACS_PI;
    P->p_flip   = 2.0 * ACS_PI;
    P->t_dwell  = 1.0;
    P->s_default = +1.0;
    P->track    = true;
    P->skip_if_not_needed = true;
    P->h_band   = 5.0;
    P->max_fails = 3;
#ifdef ACS_USE_PLACEHOLDER_TABLE
    placeholder_drag_table(&P->lut, P->A);
#else
    cfd_drag_table(&P->lut);
#endif
}

/* ------------------------------------------------------------------------------------------------ */
/* Step                                                                                             */
/* ------------------------------------------------------------------------------------------------ */
static void count_failure(ACSState *st, const ACSParams *P)
{
    st->fails++;
    if (st->fails >= P->max_fails) st->fault = true;
}

static void finish(const ACSState *st, ACSInfo *info)
{
    info->s = st->s;  info->lambda = st->lam;  info->fails = st->fails;  info->fault = st->fault;
}

static ACSOutput make_out(const ACSState *st, const ACSInfo *info, double d_cmd, double apo)
{
    ACSOutput o;
    o.d_cmd = d_cmd;  o.apo_pred = apo;  o.ok = info->ok;  o.fault = st->fault;
    return o;
}

ACSOutput acs_mpc_step(const ACSMeasurement *meas, ACSState *state, const ACSParams *P, ACSInfo *info_out)
{
    ACSInfo local;
    ACSInfo *info = info_out ? info_out : &local;
    double apo_pred = NAN, d_cmd;

    state->tick++;
    info->mode = ACS_MODE_MPC;  info->ok = false;  info->cost = NAN;  info->iters = 0;
    info->apo_stowed = NAN;  info->apo_full = NAN;  info->s = state->s;
    for (int i = 0; i < ACS_NB; i++) info->z[i] = NAN;
    info->lambda = state->lam;  info->fails = state->fails;  info->fault = state->fault;

    /* 0a. latched fault */
    if (state->fault) {
        d_cmd = state->d_prev;  info->mode = ACS_MODE_FAULT;
        finish(state, info);
        return make_out(state, info, d_cmd, apo_pred);
    }

    /* 0b. input validity */
    if (!(isfinite(meas->t) && isfinite(meas->h) && isfinite(meas->v) && isfinite(meas->p) &&
          isfinite(meas->delta_s) && isfinite(meas->c)) || meas->c <= 0.0) {
        count_failure(state, P);
        d_cmd = state->d_prev;  info->mode = ACS_MODE_BAD_INPUT;
        finish(state, info);
        return make_out(state, info, d_cmd, apo_pred);
    }

    /* 1. fin direction s [E28] */
    if (isnan(state->s)) {
        state->s = (fabs(meas->p) > P->p_db0) ? ((meas->p > 0) ? -1.0 : 1.0) : P->s_default;
        state->t_s = meas->t;
    } else if (P->track && fabs(meas->p) > P->p_flip) {
        double want = (meas->p > 0) ? -1.0 : 1.0;
        if (want != state->s && (meas->t - state->t_s) > P->t_dwell) {
            state->s = want;  state->t_s = meas->t;  state->n_flips++;
        }
    }
    const double s = state->s;

    /* actuation check */
    info->apo_stowed = apogee_hold(meas->h, meas->v, 0.0,     meas->c, P);
    info->apo_full   = apogee_hold(meas->h, meas->v, P->dmax, meas->c, P);
    if (P->skip_if_not_needed && isfinite(info->apo_stowed)) {
        double thr = state->skip_latched ? P->h_tgt + 2.0 * P->h_band : P->h_tgt + P->h_band;
        if (info->apo_stowed <= thr) {
            state->skip_latched = true;
            state->have_plan = false;  state->d_prev = 0.0;  state->fails = 0;
            d_cmd = 0.0;  apo_pred = info->apo_stowed;
            info->mode = ACS_MODE_SKIP_STOWED;  info->ok = true;
            finish(state, info);
            return make_out(state, info, d_cmd, apo_pred);
        }
        state->skip_latched = false;
    }
    info->mode = (info->apo_full > P->h_tgt) ? ACS_MODE_MPC_UNREACHABLE : ACS_MODE_MPC;

    /* 2-3. move blocking + warm start */
    const double lb = 0.0, ub = P->dmax;
    double z[ACS_NB];
    if (state->have_plan) {
        double zs[ACS_N], sum[ACS_NB] = {0};
        for (int k = 0; k < ACS_N; k++) zs[k] = state->Z[P->bidx[k]];
        for (int k = 0; k < ACS_N; k++) {
            double shifted = (k + 1 < ACS_N) ? zs[k + 1] : zs[ACS_N - 1];
            sum[P->bidx[k]] += shifted;
        }
        for (int b = 0; b < ACS_NB; b++) z[b] = sum[b] / (double)P->blocks[b];
    } else {
        for (int b = 0; b < ACS_NB; b++) z[b] = 0.25 * P->dmax;
    }
    for (int b = 0; b < ACS_NB; b++) {
        z[b] = fmin(fmax(z[b], lb), ub);
        z[b] = fmax(z[b], 0.03 * P->dmax);
    }

    Ctx ctx = { meas->h, meas->v, meas->delta_s, state->d_prev, s, meas->c };

    /* 6. Levenberg-Marquardt */
    double r[ACS_N + 1], U[ACS_N], h_apo;
    rollout(z, &ctx, P, r, U, &h_apo);
    double cost = sumsq(r, ACS_N + 1);
    double lam = state->lam;
    const double h_fd = 2e-3;
    uint32_t iters = 0;

    for (uint32_t it = 1; it <= P->max_iter; it++) {
        iters = it;
        double J[ACS_N + 1][ACS_NB], Rp[ACS_N + 1], Up[ACS_N], hp;
        for (int j = 0; j < ACS_NB; j++) {
            double stp = (z[j] + h_fd > ub) ? -h_fd : h_fd;
            double zp[ACS_NB];
            memcpy(zp, z, sizeof zp);
            zp[j] += stp;
            rollout(zp, &ctx, P, Rp, Up, &hp);
            for (int i = 0; i <= ACS_N; i++) J[i][j] = (Rp[i] - r[i]) / stp;
        }
        double g[ACS_NB], H[ACS_NB][ACS_NB], dH[ACS_NB];
        for (int a = 0; a < ACS_NB; a++) {
            g[a] = 0.0;
            for (int i = 0; i <= ACS_N; i++) g[a] += J[i][a] * r[i];
            for (int b = 0; b < ACS_NB; b++) {
                H[a][b] = 0.0;
                for (int i = 0; i <= ACS_N; i++) H[a][b] += J[i][a] * J[i][b];
            }
        }
        for (int a = 0; a < ACS_NB; a++) dH[a] = H[a][a] + 1e-9;

        static const double mult[5] = {0.1, 1.0, 10.0, 100.0, 1000.0};
        double lams[5], Zt[5][ACS_NB], Rt[5][ACS_N + 1], Jt[5];
        for (int i = 0; i < 5; i++) {
            lams[i] = lam * mult[i];
            double A[ACS_NB][ACS_NB], b[ACS_NB], x[ACS_NB];
            memcpy(A, H, sizeof A);
            memcpy(b, g, sizeof b);
            for (int a = 0; a < ACS_NB; a++) A[a][a] += lams[i] * dH[a];
            solve6(A, b, x);
            for (int a = 0; a < ACS_NB; a++) Zt[i][a] = fmin(fmax(z[a] - x[a], lb), ub);
            rollout(Zt[i], &ctx, P, Rt[i], Up, &hp);
            Jt[i] = sumsq(Rt[i], ACS_N + 1);
        }
        double Jb = NAN;  int ib = 0;                       /* MATLAB min(): first minimum, NaN ignored */
        for (int i = 0; i < 5; i++) {
            if (!isnan(Jt[i]) && (isnan(Jb) || Jt[i] < Jb)) { Jb = Jt[i]; ib = i; }
        }
        if (Jb < cost) {
            double dzn = 0.0;
            for (int a = 0; a < ACS_NB; a++) dzn = fmax(dzn, fabs(Zt[ib][a] - z[a]));
            double gain = cost - Jb;
            memcpy(z, Zt[ib], sizeof z);
            memcpy(r, Rt[ib], sizeof r);
            cost = Jb;
            lam = fmax(0.3 * lams[ib], 1e-6);
            if (dzn < 1e-4 || gain < 1e-5 * (1.0 + cost)) break;
        } else {
            lam = fmin(lam * 1e3, 1e8);
            break;
        }
    }

    /* 7. output and failure handling */
    rollout(z, &ctx, P, r, U, &h_apo);
    double d_new = U[0];
    info->cost = cost;  info->iters = iters;
    memcpy(info->z, z, sizeof z);
    if (isfinite(d_new) && isfinite(h_apo) && isfinite(cost)) {
        d_cmd = fmin(fmax(d_new, -P->dmax), P->dmax);
        apo_pred = h_apo;
        memcpy(state->Z, z, sizeof z);
        state->have_plan = true;  state->lam = lam;  state->d_prev = d_cmd;  state->fails = 0;
        info->ok = true;
    } else {
        count_failure(state, P);
        d_cmd = state->d_prev;
        info->mode = ACS_MODE_SOLVE_FAIL;
    }
    finish(state, info);
    return make_out(state, info, d_cmd, apo_pred);
}
