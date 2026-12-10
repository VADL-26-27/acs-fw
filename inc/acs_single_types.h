#ifndef ACS_SINGLE_TYPES_H_
#define ACS_SINGLE_TYPES_H_

#include "acs_single.h"

/* Controller configuration. */
struct ACSSingleParams {
    float dt;          /* Nominal update period [s] */
};

/* Persistent controller state. */
struct ACSSingleState {
    uint32_t tick;
    float last_t;
    bool initialized;
    bool fault;
};

#endif /* ACS_SINGLE_TYPES_H_ */