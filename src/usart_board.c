#include "usart_board.h"

// Each UART gets separate RX and TX buffers.
static ring_buf uart1_rx;
static ring_buf uart1_tx;
static ring_buf uart3_rx;
static ring_buf uart3_tx;

static void hardwareUsart3Init(void) {
  // ST-LINK virtual COM port: PD8 TX, PD9 RX (AF7).
  RCC->AHB4ENR |= RCC_AHB4ENR_GPIODEN;
  (void)RCC->AHB4ENR;

  const uint32_t mask = (3U << 16) | (3U << 18);
  GPIOD->AFR[1] = (GPIOD->AFR[1] & ~0xFFU) | 0x77U;
  GPIOD->OTYPER &= ~(1U << 8);
  GPIOD->OSPEEDR |= mask;
  GPIOD->PUPDR = (GPIOD->PUPDR & ~mask) | (1U << 18);
  GPIOD->MODER = (GPIOD->MODER & ~mask) | (2U << 16) | (2U << 18);
}

static void hardwareUsart1Init(void) {
  // USART1 IMU: PA9 TX and PA10 RX, alternate function 7.
  GPIOA->MODER &= ~((3U << (9 * 2)) | (3U << (10 * 2)));
  GPIOA->MODER |= (2U << (9 * 2)) | (2U << (10 * 2));

  GPIOA->AFR[1] &= ~((0xFU << 4) | (0xFU << 8));
  GPIOA->AFR[1] |= (7U << 4) | (7U << 8);

  GPIOA->OSPEEDR |= (3U << (9 * 2)) | (3U << (10 * 2));

  GPIOA->OTYPER &= ~(1U << 9);

  GPIOA->PUPDR &= ~((3U << (9 * 2)) | (3U << (10 * 2)));
}

// The callback functions must be declared before these initializers.
usart_t uart1 = {
    .regs = USART1,
    .irqn = USART1_IRQn,
    .baud_rate = 921600U,
    .rx = &uart1_rx,
    .tx = &uart1_tx,
    .enable_clock = usart_1_enable_clock,
    .init_gpio = hardwareUsart1Init,
};

usart_t uart3 = {
    .regs = USART3,
    .irqn = USART3_IRQn,
    .baud_rate = 1000000U,
    .rx = &uart3_rx,
    .tx = &uart3_tx,
    .enable_clock = usart_3_enable_clock,
    .init_gpio = hardwareUsart3Init,
};

void board_usart_init(void) {
  // H7 D2 APB prescalers encode /1, /2, /4, /8, /16.
  static const uint8_t apb_shift[8] = {0, 0, 0, 0, 1, 2, 3, 4};
  const uint32_t cfgr = RCC->D2CFGR;
  const uint32_t ppre1 = (cfgr & RCC_D2CFGR_D2PPRE1) >> RCC_D2CFGR_D2PPRE1_Pos;
  const uint32_t ppre2 = (cfgr & RCC_D2CFGR_D2PPRE2) >> RCC_D2CFGR_D2PPRE2_Pos;

  SystemCoreClockUpdate();
  uart1.clock_hz = SystemD2Clock >> apb_shift[ppre2];
  uart3.clock_hz = SystemD2Clock >> apb_shift[ppre1];

  usart_init(&uart1);
  usart_init(&uart3);
}