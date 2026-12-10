/* replay.c - feed the reference CSV (acs_mpc_step log format) through the C implementation and compare.
 *   replay <ref.csv> [alt_table.csv] [--rtol X] [--atol X] [--verbose]
 * Each case restarts at tick 1 with fresh state/params. Cases named "alt_*" use alt_table.csv.
 * Inputs are replayed exactly; the C code evolves its OWN state, so any divergence shows up and carries
 * forward (that is intentional: it checks warm start, LM damping, direction latching, fault latching). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "acs_mpc.h"
#include "acs_mpc_types.h"

#define NCOL 28
enum { C_CASE, C_TICK, C_T, C_H, C_V, C_P, C_DS, C_C, C_MODE, C_OK, C_DCMD, C_APO, C_APOSTOW, C_APOFULL,
       C_S, C_NFLIPS, C_SKIPL, C_FAILS, C_FAULT, C_COST, C_ITERS, C_LAMBDA, C_Z1 /* .. C_Z1+5 */ };

static const char *COLN[NCOL] = {"case_id","tick","t","h","v","p","delta_s","c","mode","ok","d_cmd","apo_pred",
    "apo_stowed","apo_full","s","n_flips","skip_latched","fails","fault","cost","iters","lambda",
    "z1","z2","z3","z4","z5","z6"};
static const char *MODES[] = {"mpc","mpc_unreachable","skip_stowed","bad_input","solve_fail","fault"};

static double rtol = 1e-6, abstol = 1e-9;          /* columns independent of the LM linear solve */
static double lm_rtol = 1e-4, lm_abstol = 1e-4;    /* d_cmd, apo_pred, cost, z1..z6: depend on LM step selection */
static int strict_lambda = 0;                      /* lambda is informational unless --strict-lambda */
static long n_mismatch = 0, n_rows = 0, n_skipped = 0;
static double max_abs[NCOL], max_rel[NCOL];
static long col_bad[NCOL];

static void mismatch(const char *cs, long tick, int col, double ref, double got)
{
    col_bad[col]++;  n_mismatch++;
    if (n_mismatch <= 25)
        printf("MISMATCH case=%s tick=%ld col=%s ref=%.12g c=%.12g\n", cs, tick, COLN[col], ref, got);
}

static int cmp_num(const char *cs, long tick, int col, double ref, double got)
{
    if (isnan(ref) && isnan(got)) return 1;
    if (isinf(ref) && isinf(got) && ((ref > 0) == (got > 0))) return 1;
    if (!isfinite(ref) || !isfinite(got)) { mismatch(cs, tick, col, ref, got); return 0; }
    double e = fabs(ref - got), rel = e / (fabs(ref) > 1e-300 ? fabs(ref) : 1.0);
    if (e > max_abs[col]) max_abs[col] = e;
    if (rel > max_rel[col]) max_rel[col] = rel;
    int lm = (col == C_DCMD || col == C_APO || col == C_COST || (col >= C_Z1 && col < C_Z1 + 6));
    if (col == C_LAMBDA && !strict_lambda) return 1;
    double rt = lm ? lm_rtol : rtol, at = lm ? lm_abstol : abstol;
    if (e > at + rt * fabs(ref)) { mismatch(cs, tick, col, ref, got); return 0; }
    return 1;
}

static int cmp_int(const char *cs, long tick, int col, long ref, long got)
{
    if (ref == got) return 1;
    mismatch(cs, tick, col, (double)ref, (double)got);
    return 0;
}

static int split(char *line, char *f[], int max)
{
    int n = 0;  char *p = line;
    while (n < max) {
        f[n++] = p;
        char *c = strchr(p, ',');
        if (!c) break;
        *c = 0;  p = c + 1;
    }
    for (int i = 0; i < n; i++) {               /* strip trailing CR/LF from the last field */
        size_t L = strlen(f[i]);
        while (L && (f[i][L-1] == '\n' || f[i][L-1] == '\r')) f[i][--L] = 0;
    }
    return n;
}

static int load_alt(const char *file, ACSParams *P)
{
    static double vel[ACS_LUT_MAX_VEL], ang[ACS_LUT_MAX_ANG], cd[ACS_LUT_MAX_ANG * ACS_LUT_MAX_VEL];
    FILE *fp = fopen(file, "r");  char line[4096], *f[64];
    if (!fp) return 0;
    uint32_t nv = 0, na = 0;
    if (!fgets(line, sizeof line, fp)) { fclose(fp); return 0; }
    int n = split(line, f, 64);
    for (int j = 1; j < n && nv < ACS_LUT_MAX_VEL; j++) vel[nv++] = strtod(f[j], NULL);
    while (fgets(line, sizeof line, fp) && na < ACS_LUT_MAX_ANG) {
        n = split(line, f, 64);
        if (n < 2) continue;
        ang[na] = strtod(f[0], NULL) * 3.14159265358979323846 / 180.0;
        for (uint32_t j = 0; j < nv; j++) cd[na * nv + j] = strtod(f[1 + j], NULL);
        na++;
    }
    fclose(fp);
    return acs_mpc_set_drag_table(P, na, ang, nv, vel, cd);
}

int main(int argc, char **argv)
{
    const char *ref = NULL, *alt = NULL;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--rtol") && i + 1 < argc) rtol = atof(argv[++i]);
        else if (!strcmp(argv[i], "--lm-rtol") && i + 1 < argc) lm_rtol = atof(argv[++i]);
        else if (!strcmp(argv[i], "--lm-atol") && i + 1 < argc) lm_abstol = atof(argv[++i]);
        else if (!strcmp(argv[i], "--strict-lambda")) strict_lambda = 1;
        else if (!strcmp(argv[i], "--atol") && i + 1 < argc) abstol = atof(argv[++i]);
        else if (!ref) ref = argv[i];
        else alt = argv[i];
    }
    if (!ref) { fprintf(stderr, "usage: replay ref.csv [alt_table.csv] [--rtol X] [--atol X]\n"); return 2; }
    FILE *fp = fopen(ref, "r");
    if (!fp) { fprintf(stderr, "cannot open %s\n", ref); return 2; }

    static ACSParams P;  static ACSState S;  ACSInfo I;
    char line[8192], *f[NCOL + 4], cur_case[128] = "", skip_case[128] = "";
    int have_state = 0;
    long line_no = 0;

    if (!fgets(line, sizeof line, fp)) { fprintf(stderr, "empty reference\n"); return 2; }
    if (split(line, f, NCOL + 4) != NCOL) { fprintf(stderr, "header: expected %d columns\n", NCOL); return 2; }

    while (fgets(line, sizeof line, fp)) {
        line_no++;
        int n = split(line, f, NCOL + 4);
        if (n != NCOL) { fprintf(stderr, "line %ld: %d columns, expected %d\n", line_no + 1, n, NCOL); return 2; }
        const char *cs = f[C_CASE];
        long tick = strtol(f[C_TICK], NULL, 10);

        if (strcmp(cs, cur_case) != 0 || tick == 1) {                 /* new case: fresh params and state */
            strncpy(cur_case, cs, sizeof cur_case - 1);
            acs_mpc_default_params(&P);  acs_mpc_init_state(&S);  have_state = 1;
            skip_case[0] = 0;
            if (!strncmp(cs, "alt_", 4) && !(alt && load_alt(alt, &P))) {
                printf("SKIP case %s (no/invalid alt table)\n", cs);
                strncpy(skip_case, cs, sizeof skip_case - 1);
            }
        }
        if (!have_state || !strcmp(skip_case, cs)) { n_skipped++; continue; }

        ACSMeasurement m = { strtod(f[C_T],0), strtod(f[C_H],0), strtod(f[C_V],0), strtod(f[C_P],0),
                             strtod(f[C_DS],0), strtod(f[C_C],0) };
        ACSOutput o = acs_mpc_step(&m, &S, &P, &I);
        n_rows++;

        int mode_ref = -1;
        for (int k = 0; k < 6; k++) if (!strcmp(f[C_MODE], MODES[k])) mode_ref = k;
        cmp_int(cs, tick, C_TICK,    tick, S.tick);
        cmp_int(cs, tick, C_MODE,    mode_ref, (int)I.mode);
        cmp_int(cs, tick, C_OK,      atol(f[C_OK]) != 0, o.ok);
        cmp_num(cs, tick, C_DCMD,    strtod(f[C_DCMD], 0),    o.d_cmd);
        cmp_num(cs, tick, C_APO,     strtod(f[C_APO], 0),     o.apo_pred);
        cmp_num(cs, tick, C_APOSTOW, strtod(f[C_APOSTOW], 0), I.apo_stowed);
        cmp_num(cs, tick, C_APOFULL, strtod(f[C_APOFULL], 0), I.apo_full);
        cmp_num(cs, tick, C_S,       strtod(f[C_S], 0),       I.s);
        cmp_int(cs, tick, C_NFLIPS,  atol(f[C_NFLIPS]),  S.n_flips);
        cmp_int(cs, tick, C_SKIPL,   atol(f[C_SKIPL]),   S.skip_latched);
        cmp_int(cs, tick, C_FAILS,   atol(f[C_FAILS]),   I.fails);
        cmp_int(cs, tick, C_FAULT,   atol(f[C_FAULT]) != 0, I.fault);
        cmp_int(cs, tick, C_FAULT,   atol(f[C_FAULT]) != 0, o.fault);
        cmp_num(cs, tick, C_COST,    strtod(f[C_COST], 0),    I.cost);
        cmp_int(cs, tick, C_ITERS,   atol(f[C_ITERS]),   I.iters);
        cmp_num(cs, tick, C_LAMBDA,  strtod(f[C_LAMBDA], 0),  I.lambda);
        for (int k = 0; k < 6; k++) cmp_num(cs, tick, C_Z1 + k, strtod(f[C_Z1 + k], 0), I.z[k]);
    }
    fclose(fp);

    printf("\nrows replayed: %ld   skipped: %ld\ntolerance: rtol=%g atol=%g | LM-dependent cols (d_cmd apo_pred cost z): rtol=%g atol=%g | lambda %s\n", n_rows, n_skipped, rtol, abstol, lm_rtol, lm_abstol, strict_lambda ? "strict" : "informational");
    printf("%-14s %12s %12s %8s\n", "column", "max abs err", "max rel err", "bad");
    for (int c = 0; c < NCOL; c++)
        if (max_abs[c] > 0 || col_bad[c]) printf("%-14s %12.3g %12.3g %8ld\n", COLN[c], max_abs[c], max_rel[c], col_bad[c]);
    if (n_rows == 0) { printf("FAIL: nothing was replayed\n"); return 1; }
    printf(n_mismatch ? "\nFAIL: %ld mismatching values\n" : "\nPASS\n", n_mismatch);
    return n_mismatch ? 1 : 0;
}
