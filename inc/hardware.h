#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "stm32h7xx.h"

// Call once after ST startup. Inspect hardware_status if initialization stops.
typedef enum {
    HW_START, HW_REVISION, HW_RESET_CLOCK, HW_SUPPLY, HW_VOS1, HW_VOS0,
    HW_FLASH, HW_HSE, HW_PLL1, HW_SWITCH, HW_FREQUENCY, HW_TICK, HW_READY
} hardware_status_t;
extern volatile hardware_status_t hardware_status;
void hardwareInit(void);
void clock_init(void);
void timer_init(void);
void led0Init(void);
void led0Set(bool on);
void latch_init(void);
void enable_12V(void);
