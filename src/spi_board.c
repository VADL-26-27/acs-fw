#include "spi_board.h"

static void hardwareSPI3Init(void) {
  RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN;
  (void)RCC->AHB1ENR;

  // Pre-load CS high before making output (PC13-15)
  GPIOC->BSRR = ((1U << 13) | (1U << 14) | (1U << 15));

  // Push-Pull on PC13-15 (CS), PB5 (MOSI), PB3 (SCLK), PB4 is irrelevant as it is MISO
  GPIOB->OTYPER &= ~((1U << 3) | (1U << 5));
  GPIOC->OTYPER &= ~((1U << 13) | (1U << 14) | (1U << 15));

  // CS (PC13-15) Pull up, SCLK (PB3) pull down, none for MISO/MOSI (PB4/5)
  GPIOB->PUPDR &= ~((3U << 3 * 2) | (3U << 4 * 2) | (3U << 5 * 2));
  GPIOC->PUPDR &= ~((3U << 13 * 2) | (3U << 14 * 2) | (3U << 15 * 2));

  GPIOB->PUPDR |= ((2U << 3 * 2));
  GPIOC->PUPDR |= ((1U << 13 * 2) | (1U << 14 * 2) | (1U << 15 * 2));

  // Clear PB3/4/5 alternate function, then set to SPI3 (AF6) (PC13-15 keep as GPIO,
  // as CS needs to be GPIO)
  GPIOB->AFR[0] &=
      ~((0xFU << 3 * 4) | (0xFU << 4 * 4) | (0xFU << 5 * 4));
  GPIOB->AFR[0] |= ((6U << 3 * 4) | (6U << 4 * 4) | (6U << 5 * 4));
  
  GPIOC->AFR[1] &=
      ~((0xFU << 5 * 4) | (0xFU << 6 * 4) | (0xFU << 7 * 4));

  // Medium Speed for PB3/5, PC13-15 set low
  GPIOB->OSPEEDR &=
      ~((3U << 3 * 2) | (3U << 4 * 2) | (3U << 5 * 2));
  GPIOB->OSPEEDR |= ((1U << 3 * 2) | (1U << 5 * 2));

  GPIOC->OSPEEDR &=
      ~((3U << 13 * 2) | (3U << 14 * 2) | (3U << 15 * 2));
  // GPIOC->OSPEEDR |= ((1U << 13 * 2) | (1U << 14 * 2) | (1U << 15 * 2));

  // Clear PB3/4/5 and then set them to alternate function, keep PC13-15 (CS) as
  // GPIO
  GPIOB->MODER &=
      ~((3U << 3 * 2) | (3U << 4 * 2) | (3U << 5 * 2));
  GPIOB->MODER |=
      ((2U << 3 * 2) | (2U << 4 * 2) | (2U << 5 * 2));

  GPIOC->MODER &=
      ~((3U << 13 * 2) | (3U << 14 * 2) | (3U << 15 * 2));
  GPIOC->MODER |=
      ((1U << 13 * 2) | (1U << 14 * 2) | (1U << 15 * 2));
}

static void hardwareSPI1Init(void) {
  RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
  (void)RCC->AHB1ENR;

  // Pre-load CS high before making output
  GPIOA->BSRR = (1U << 4);

  // Push-Pull on PA4/5/7, PA6 is irrelevant as it is MISO
  GPIOA->OTYPER &= ~((1U << 4) | (1U << 5) | (1U << 7));

  // CS (PA4) Pull up, SCLK (PA5) pull down, none for MISO/MOSI (PA6/7)
  GPIOA->PUPDR &=
      ~((3U << 4 * 2) | (3U << 5 * 2) | (3U << 6 * 2) | (3U << 7 * 2));
  GPIOA->PUPDR |= ((1U << 4 * 2) | (2U << 5 * 2));

  // Clear PA5/6/7 alternate function, then set to SPI1 (AF5) (PA4 keep as GPIO,
  // as CS needs to be GPIO)
  GPIOA->AFR[0] &=
      ~((0xFU << 4 * 4) | (0xFU << 5 * 4) | (0xFU << 6 * 4) | (0xFU << 7 * 4));
  GPIOA->AFR[0] |= ((5U << 5 * 4) | (5U << 6 * 4) | (5U << 7 * 4));

  // Medium Speed for PA4/5/7 (None for PA6 doesn't need it since it is MISO)
  GPIOA->OSPEEDR &=
      ~((3U << 4 * 2) | (3U << 5 * 2) | (3U << 6 * 2) | (3U << 7 * 2));
  GPIOA->OSPEEDR |= ((1U << 4 * 2) | (1U << 5 * 2) | (1U << 7 * 2));

  // Clear PA4/5/6/7 and then set them to alternate function, keep PA4 (CS) as
  // GPIO
  GPIOA->MODER &=
      ~((3U << 4 * 2) | (3U << 5 * 2) | (3U << 6 * 2) | (3U << 7 * 2));
  GPIOA->MODER |=
      ((1U << 4 * 2) | (2U << 5 * 2) | (2U << 6 * 2) | (2U << 7 * 2));
}

static void flash_cs_high(void) { GPIOA->BSRR = (1U << 4); }

static void flash_cs_low(void) { GPIOA->BSRR = (1U << 20); }

spi_t spi1 = {
    .regs = SPI1,
    .dma = DMA2,
    .tx_dma = DMA2_Stream3,
    .rx_dma = DMA2_Stream0,
    .tx_dma_irqn = DMA2_Stream3_IRQn,
    .rx_dma_irqn = DMA2_Stream0_IRQn,
    .irqn = SPI1_IRQn,
    .enable_clock = spi1_enable_clock,
    .init_gpio = hardwareSPI1Init,
    .reset_periphreal = spi1_reset_periphreal,
    .busy = false,
    .rx_dma_done = false,
    .tx_dma_done = false,
    .error = false,
    .tx_dummy = 0xFFU,
    .rx_dummy = 0xFFU,
    .result = SPI_RESULT_NONE,
    .using_dma = true,
    .baud_rate_bits = 0U,
};

flash_t flash = {
    .spi = &spi1,
    .cs_high = flash_cs_high,
    .cs_low = flash_cs_low,
};

spi_t spi3 = {
    .regs = SPI3,
    .enable_clock = spi3_enable_clock,
    .init_gpio = hardwareSPI3Init,
    .using_dma = false,
    .baud_rate_bits = SPI_CR1_BR_2,  // PCLK1 / 32
};

static void pc15_low(void) { GPIOC->BSRR = 1U << (15 + 16); }
static void pc15_high(void) { GPIOC->BSRR = 1U << 15; }

static void pc14_low(void) { GPIOC->BSRR = 1U << (14 + 16); }
static void pc14_high(void) { GPIOC->BSRR = 1U << 14; }

static void pc13_low(void) { GPIOC->BSRR = 1U << (13 + 16); }
static void pc13_high(void) { GPIOC->BSRR = 1U << 13; }

// Index order follows the SERVO_CONTROL sheet ports CS1, CS2, CS3.
const encoder_t encoders[NUM_ENCODERS] = {
    [0] = { .spi = &spi3, .cs_low = pc15_low, .cs_high = pc15_high },
    [1] = { .spi = &spi3, .cs_low = pc14_low, .cs_high = pc14_high },
    [2] = { .spi = &spi3, .cs_low = pc13_low, .cs_high = pc13_high },
};

void board_spi_init(void) {
  spi_init(&spi1);
  flash_init(&flash);
  encoder_init();
}