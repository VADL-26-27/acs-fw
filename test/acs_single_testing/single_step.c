/* Host-only smoke test of the inert controller stub. */
#include <stdio.h>
#include "acs_single.h"
#include "acs_single_types.h"
int main(void) {
    ACSSingleState s;
    ACSSingleParams p;
    ACSSingleInfo i = {0};
    acs_single_init_state(&s);
    acs_single_default_params(&p);
    const ACSSingleMeasurement m = { .t = 0.0f, .accel = 9.80665f };
    ACSSingleOutput o = acs_single_step(&m, &s, &p, &i);
    printf("d_cmd %.9g\napo_pred %.9g\nout_ok %d\nout_fault %d\nmode %d\ninfo_ok %d\ninfo_fault %d\n", (double)o.d_cmd, (double)o.apo_pred, (int)o.ok, (int)o.fault, (int)i.mode, (int)i.ok, (int)i.fault);
    return 0;
}
