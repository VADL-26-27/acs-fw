#ifndef HARDWARE_H_
#define HARDWARE_H_

#include "stm32f4xx.h"
#include "stm32f413xx.h"
#include <stdint.h>
#include <stdbool.h>

void hardwareInit(void);

// PA0 is active-low, PB7 is active-high
static inline void leds_on(void) {
  GPIOA->BSRR = (1U << (0 + 16)); // PA0 low  = on
  GPIOB->BSRR = (1U << 7);        // PB7 high = on
}

static inline void leds_off(void) {
  GPIOA->BSRR = (1U << 0);        // PA0 high = off
  GPIOB->BSRR = (1U << (7 + 16)); // PB7 low  = off
}

static inline void landing_led_on(void) {
  GPIOB->BSRR = (1U << (6 + 16)); // PB6 low = on
}

static inline void landing_led_off(void) {
  GPIOB->BSRR = (1U << 6);        // PB6 high = off
}

#endif // HARDWARE_H_