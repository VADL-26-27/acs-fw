/* single_step.c - one acs_mpc_step call on a FRESH state; prints "name value" lines for comparison.
 *   single_step <out.txt> t h v p delta_s c [h_tgt]      (h_tgt NaN or omitted = default) */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "acs_mpc.h"
#include "acs_mpc_types.h"

static const char *MODES[] = {"mpc","mpc_unreachable","skip_stowed","bad_input","solve_fail","fault"};

int main(int argc, char **argv)
{
    if (argc < 7) { fprintf(stderr, "usage: single_step out.txt t h v p delta_s c [h_tgt]\n"); return 2; }
    static ACSParams P;  static ACSState S;  ACSInfo I;
    acs_mpc_default_params(&P);  acs_mpc_init_state(&S);
    if (argc > 8) { double ht = strtod(argv[8], NULL); if (!isnan(ht)) P.h_tgt = ht; }
    ACSMeasurement m = { strtod(argv[2],0), strtod(argv[3],0), strtod(argv[4],0),
                         strtod(argv[5],0), strtod(argv[6],0), strtod(argv[7],0) };
    ACSOutput o = acs_mpc_step(&m, &S, &P, &I);

    FILE *f = fopen(argv[1], "w");
    if (!f) { perror(argv[1]); return 2; }
    fprintf(f, "d_cmd %.17g\napo_pred %.17g\nout_ok %d\nout_fault %d\n", o.d_cmd, o.apo_pred, o.ok, o.fault);
    fprintf(f, "mode %s\ninfo_ok %d\ncost %.17g\niters %u\napo_stowed %.17g\napo_full %.17g\ns %.17g\n",
            MODES[I.mode], I.ok, I.cost, I.iters, I.apo_stowed, I.apo_full, I.s);
    for (int k = 0; k < 6; k++) fprintf(f, "z%d %.17g\n", k + 1, I.z[k]);
    fprintf(f, "lambda %.17g\nfails %u\ninfo_fault %d\n", I.lambda, I.fails, I.fault);
    fclose(f);
    return 0;
}
