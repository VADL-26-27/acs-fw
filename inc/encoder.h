#ifndef ENCODER_H_
#define ENCODER_H_

#define NUM_ENCODERS 3U
#define ENCODER_PACKET_SIZE 2U
#include <stdint.h>
#include "spi.h"

// Last valid single-turn angle in degrees, indexed by SERVO_CONTROL port order.
extern float encoder_pos[NUM_ENCODERS];

// Call initially after servo is moved to the beginning position to zero out the encoders
uint8_t zero_encoders(void);

// Call from foreground with SysTick running, encoder power stable and shafts stationary.
void encoder_init(void);

// Bit i is set when this call refreshed encoder_pos[i].
uint8_t read_encoders(void);

typedef struct {
    spi_t *spi;
    void (*cs_low)(void);
    void (*cs_high)(void);
} encoder_t;

#endif // ENCODER_H_