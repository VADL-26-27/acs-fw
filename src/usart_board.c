#include "usart_board.h"

// Each UART gets separate RX and TX buffers.
static ring_buf uart1_rx;
static ring_buf uart1_tx;
static ring_buf uart2_rx;
static ring_buf uart2_tx;
static ring_buf uart6_rx;
static ring_buf uart6_tx;

static void hardwareUsart2Init(void) {
  // PA2 TX, PA3 RX
  GPIOA->MODER &= ~((3U << 2 * 2) | (3U << 3 * 2));
  GPIOA->MODER |= ((2U << 2 * 2) | (2U << 3 * 2));

  // Alternate function 7
  GPIOA->AFR[0] &= ~((0xFU << 2 * 4) | (0xFU << 3 * 4));
  GPIOA->AFR[0] |= ((7U << 2 * 4) | (7U << 3 * 4));

  GPIOA->OSPEEDR |= ((3U << 2 * 2) | (3U << 3 * 2));

  GPIOA->OTYPER &= ~(1U << 2);

  GPIOA->PUPDR &= ~((3U << 2 * 2) | (3U << 3 * 2));
}

static void hardwareUsart1Init(void) {
  // PA9 TX, PA10 RX
  GPIOA->MODER &= ~((3U << (9 * 2)) | (3U << (10 * 2)));
  GPIOA->MODER |= (2U << (9 * 2)) | (2U << (10 * 2));

  // Alternate function 7
  GPIOA->AFR[1] &= ~((0xFU << 4) | (0xFU << 8));
  GPIOA->AFR[1] |= (7U << 4) | (7U << 8);

  GPIOA->OSPEEDR |= (3U << (9 * 2)) | (3U << (10 * 2));

  GPIOA->OTYPER &= ~(1U << 9);

  GPIOA->PUPDR &= ~((3U << (9 * 2)) | (3U << (10 * 2)));
}

static void hardwareUsart6Init(void) {
  // Enable GPIOA peripheral clock.
  RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
  (void)RCC->AHB1ENR;

  // PA11 alternate function mode.
  GPIOA->MODER &= ~(3U << (11 * 2));
  GPIOA->MODER |= (2U << (11 * 2));

  // PA11 alternate function 8 (USART6_TX).
  GPIOA->AFR[1] &= ~(0xFU << (3 * 4));
  GPIOA->AFR[1] |= (8U << (3 * 4));

  // High-speed GPIO.
  GPIOA->OSPEEDR |= (3U << (11 * 2));

  // Open-drain output for half-duplex operation.
  GPIOA->OTYPER |= (1U << 11);

  // No internal pull-up or pull-down.
  // External pull-up required.
  GPIOA->PUPDR &= ~(3U << (11 * 2));
}

usart_t uart1 = {
    .regs = USART1,
    .irqn = USART1_IRQn,
    .clock_hz = 50000000U,
    .baud_rate = 115200U,
    .rx = &uart1_rx,
    .tx = &uart1_tx,
    .enable_clock = usart_1_enable_clock,
    .init_gpio = hardwareUsart1Init,
};

usart_t uart2 = {
    .regs = USART2,
    .irqn = USART2_IRQn,
    .clock_hz = 50000000U,
    .baud_rate = 1000000U,
    .rx = &uart2_rx,
    .tx = &uart2_tx,
    .enable_clock = usart_2_enable_clock,
    .init_gpio = hardwareUsart2Init,
};

usart_t uart6 = {
    .regs = USART6,
    .irqn = USART6_IRQn,
    .clock_hz = 50000000U,
    .baud_rate = 1000000U,
    .rx = &uart6_rx,
    .tx = &uart6_tx,
    .half_duplex = true,
    .enable_clock = usart_6_enable_clock,
    .init_gpio = hardwareUsart6Init,
};

void board_usart_init(void) {
  uint32_t cfgr = RCC->CFGR;
  uint32_t ppre1 = (cfgr & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos;
  uint32_t ppre2 = (cfgr & RCC_CFGR_PPRE2) >> RCC_CFGR_PPRE2_Pos;

  uart1.clock_hz = SystemCoreClock >> APBPrescTable[ppre2];
  uart2.clock_hz = SystemCoreClock >> APBPrescTable[ppre1];
  uart6.clock_hz = SystemCoreClock >> APBPrescTable[ppre2];

  uart2.baud_rate = uart2.clock_hz == 50000000U
                        ? 1000000U
                        : 500000U;

  usart_init(&uart1);
  usart_init(&uart2);
  usart_init(&uart6);
}