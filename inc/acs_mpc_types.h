#ifndef ACS_MPC_TYPES_H_
#define ACS_MPC_TYPES_H_
/* Struct bodies for ACSParams / ACSState. Include this (instead of just acs_mpc.h) wherever you
 * need to allocate or tweak them. acs_mpc.h stays exactly as specified. */

#include <stdbool.h>
#include <stdint.h>
#include "acs_mpc.h"

#define ACS_N            20   /* horizon steps */
#define ACS_NB           6    /* move blocks   */
#define ACS_LUT_MAX_ANG  32   /* drag table capacity (angles)     */
#define ACS_LUT_MAX_VEL  32   /* drag table capacity (velocities) */

typedef struct {
    uint32_t n_ang, n_vel;
    double ang[ACS_LUT_MAX_ANG];                      /* [rad], increasing, ang[0] = 0 */
    double vel[ACS_LUT_MAX_VEL];                      /* [m/s], increasing             */
    double cd[ACS_LUT_MAX_ANG][ACS_LUT_MAX_VEL];      /* total-vehicle C_D [ang][vel]  */
} ACSDragTable;

struct ACSParams {
    double g, h_tgt, h_launch, T0, m, d, A, dmax, tau, rate_max, dt;
    uint32_t blocks[ACS_NB];
    uint32_t bidx[ACS_N];          /* 0-based step -> block */
    uint32_t max_iter;
    double w_apo, w_dd;
    double p_db0, p_flip, t_dwell, s_default;
    bool track;
    bool skip_if_not_needed;
    double h_band;
    uint32_t max_fails;
    ACSDragTable lut;
};

struct ACSState {
    uint32_t tick;
    double Z[ACS_NB];
    bool have_plan;
    double lam;
    double d_prev;
    double s;                      /* NaN until first engagement */
    double t_s;
    uint32_t n_flips;
    uint32_t fails;
    bool fault;
    bool skip_latched;
};

/* Replace the drag table (CFD data). ang_rad[0] must be 0, both axes strictly increasing,
 * n_ang >= 2, n_vel >= 1, all C_D > 0 and finite. cd is row-major [n_ang][n_vel].
 * Returns false (params untouched) on any violation. Call at boot, not mid-flight. */
bool acs_mpc_set_drag_table(ACSParams *params, uint32_t n_ang, const double *ang_rad,
                            uint32_t n_vel, const double *vel, const double *cd);

#endif
