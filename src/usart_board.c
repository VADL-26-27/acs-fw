#include "usart_board.h"

static ring_buf uart1_rx;
static ring_buf uart1_tx;
static ring_buf uart2_rx;
static ring_buf uart2_tx;
static ring_buf uart6_tx;

static void hardwareUsart2Init(void) {
  // Clear PA2/PA3, Make PA2/PA3 Alternate Function Mode
  GPIOA->MODER &= ~((3U << 2 * 2) | (3U << 3 * 2));
  GPIOA->MODER |= ((2U << 2 * 2) | (2U << 3 * 2));

  // Clear PA2/PA3 Alternate Functions, Make PA2/PA3 Alternate Functions USART2
  // (AF7)
  GPIOA->AFR[0] &= ~((0xFU << 2 * 4) | (0xFU << 3 * 4));
  GPIOA->AFR[0] |= ((7U << 2 * 4) | (7U << 3 * 4));

  // High Speed for PA2/PA3
  GPIOA->OSPEEDR |= ((3U << 2 * 2) | (3U << 3 * 2));

  // Push PULL TX (PA2)
  GPIOA->OTYPER &= ~(1U << 2);

  // No pull up, no pull down
  GPIOA->PUPDR &= ~((3U << 2 * 2) | (3U << 3 * 2));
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

static void hardwareUsart6Init(void) {
  // USART6 servo: PA11 TX, alternate function 8.
  GPIOA->AFR[1] &= ~(0xFU << 12);
  GPIOA->AFR[1] |= 8U << 12;

  GPIOA->OSPEEDR |= 3U << (11 * 2); // High speed
  GPIOA->OTYPER &= ~(1U << 11); // Push-pull
  GPIOA->PUPDR &= ~(3U << (11 * 2)); // No pull-up or pull-down

  GPIOA->MODER &= ~(3U << (11 * 2));
  GPIOA->MODER |= 2U << (11 * 2);
}

// The callback functions must be declared before these initializers.
usart_t uart1 = {
    .regs = USART1,
    .irqn = USART1_IRQn,
    .clock_hz = 50000000U,
    .baud_rate = 921600U,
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

// PA11 drives the servo wire directly. Send commands that produce no reply.
usart_t uart6 = {
    .regs = USART6,
    .irqn = USART6_IRQn,
    .clock_hz = 50000000U,
    .baud_rate = 1000000U,
    .rx = NULL,
    .tx = &uart6_tx,
    .enable_clock = usart_6_enable_clock,
    .init_gpio = hardwareUsart6Init,
};

void board_usart_init(void) {
  uint32_t cfgr = RCC->CFGR;
  uint32_t ppre1 = (cfgr & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos;
  uint32_t ppre2 = (cfgr & RCC_CFGR_PPRE2) >> RCC_CFGR_PPRE2_Pos;
  uint32_t pclk2 = SystemCoreClock >> APBPrescTable[ppre2];

  uart1.clock_hz = pclk2;
  uart2.clock_hz = SystemCoreClock >> APBPrescTable[ppre1];
  uart6.clock_hz = pclk2;
  uart2.baud_rate = uart2.clock_hz == 50000000U ? 1000000U : 500000U;

  usart_init(&uart1);
  usart_init(&uart2);
  usart_init(&uart6);
}
