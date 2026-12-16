#ifndef HARDWARE_H_
#define HARDWARE_H_

#include "stm32f4xx.h"
#include "stm32f413xx.h"
#include <stdint.h>
#include <stdbool.h>

void hardwareInit(void);

static inline void landing_led_on(void) {
  GPIOB->BSRR = (1U << 6); // PB6 low = on
}

static inline void landing_led_off(void) {
  GPIOB->BSRR = (1U << (6 + 16));        // PB6 high = off
}

static inline void turn_on(GPIO_TypeDef* gpio, uint8_t pin) {
  gpio->BSRR = (1U << pin); // External LEDs assume active HIGH
}

static inline void turn_off(GPIO_TypeDef* gpio, uint8_t pin) {
  gpio->BSRR = (1U << (pin + 16));
}

static inline void blink_led(uint8_t* blink, GPIO_TypeDef* gpio, uint8_t pin) {
  if (*blink) {
    turn_on(gpio, pin);
  }
  else {
    turn_off(gpio, pin);
  }
  *blink = !*blink;
}

static inline void alternate_leds(uint8_t* blink, GPIO_TypeDef* gpio1, GPIO_TypeDef* gpio2, uint8_t pin1, uint8_t pin2) {
  if (*blink) {
    turn_on(gpio1, pin1);
    turn_off(gpio2, pin2);
  }
  else {
    turn_off(gpio1, pin1);
    turn_on(gpio2, pin2);
  }
  *blink = !*blink;
}

#endif // HARDWARE_H_