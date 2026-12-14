#include "encoder.h"
#include "spi_board.h"
#include "spi.h"

float encoder_pos[NUM_ENCODERS];
static bool initialized;

static void wait_us(uint32_t us) {
  uint32_t cycles = ((SystemCoreClock + 999999U) / 1000000U) * us;
  uint32_t start = DWT->CYCCNT;
  while ((uint32_t)(DWT->CYCCNT - start) < cycles) {
  }
}

void encoder_init(void) {
  spi_init(&spi3); // Board GPIO initialization drives all three CS lines high.
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  initialized = true;
}

bool encoder_exchange(uint8_t i, uint8_t command, uint8_t packet[ENCODER_PACKET_SIZE]) {
  const encoder_t *encoder = &encoders[i];
  
  encoder->cs_low();
  wait_us(3U); // T_CLK >= 2.5 us
  bool ok = spi_exchange_byte(encoder->spi, 0x00, &packet[0]);
  
  if (ok) {
    wait_us(3U); // T_B >= 2.5 us
    ok = spi_exchange_byte(encoder->spi, command, &packet[1]);
  }
  
  wait_us(3U); // T_R
  encoder->cs_high();

  if (!ok) {
    // Discard any pending byte or sticky SPI error before the next CS.
    RCC->APB1RSTR |= RCC_APB1RSTR_SPI3RST;
    (void)RCC->APB1RSTR;
    RCC->APB1RSTR &= ~RCC_APB1RSTR_SPI3RST;
    spi_init(encoder->spi);
  }

  wait_us(40U);
  return ok;
}

uint8_t zero_encoders(void) {
  uint8_t zeroed = 0;
  uint8_t packet[ENCODER_PACKET_SIZE];
  if (initialized) {
    for (uint8_t i = 0; i < NUM_ENCODERS; ++i) {
      if (encoder_exchange(i, 0x70U, packet))
        zeroed |= 1U << i;
    }
  }
  
  delay_ms(201U);
  return zeroed;
}

static bool encoder_read(uint8_t i) {
  const encoder_t *encoder = &encoders[i];
  uint8_t packet[ENCODER_PACKET_SIZE];
  encoder->cs_low();
  wait_us(3U); // T_CLK >= 2.5 us
  bool received = spi_exchange_byte(encoder->spi, 0U, &packet[0]);
  if (received) {
    wait_us(3U); // T_B >= 2.5 us
    received = spi_exchange_byte(encoder->spi, 0U, &packet[1]);
  }
  wait_us(3U); // T_R
  encoder->cs_high();
  if (!received) {
    // Discard any pending byte or sticky SPI error before the next CS.
    RCC->APB1RSTR |= RCC_APB1RSTR_SPI3RST;
    (void)RCC->APB1RSTR;
    RCC->APB1RSTR &= ~RCC_APB1RSTR_SPI3RST;
    spi_init(encoder->spi);
  }
  wait_us(40U); // T_CS, including between consecutive read_encoders calls
  if (!received)
    return false;

  uint16_t frame = ((uint16_t)packet[0] << 8) | packet[1];
  // Each alternating-bit group, including its check bit, has odd parity.
  if ((frame & 3U) || !__builtin_parity(frame & 0xAAAAU) ||
      !__builtin_parity(frame & 0x5555U))
    return false;

  encoder_pos[i] = ((frame & 0x3FFFU) >> 2) * (360.0f / 4096.0f);
  return true;
}

uint8_t read_encoders(void) {
  uint8_t refreshed = 0;
  if (initialized) {
    for (uint8_t i = 0; i < NUM_ENCODERS; ++i) {
      if (encoder_read(i))
        refreshed |= 1U << i;
    }
  }
  return refreshed;
}
