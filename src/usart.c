#include "usart.h"

void usart_1_enable_clock(void) {
  RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
  RCC->APB2LPENR |= RCC_APB2LPENR_USART1LPEN;
}

void usart_3_enable_clock(void) {
  RCC->D2CCIP2R &= ~RCC_D2CCIP2R_USART28SEL; // PCLK1
  RCC->APB1LENR |= RCC_APB1LENR_USART3EN;
  RCC->APB1LLPENR |= RCC_APB1LLPENR_USART3LPEN;
}

void usart_init(usart_t *port) {
  init_buf(port->rx);
  init_buf(port->tx);

  port->enable_clock();
  port->init_gpio();

  port->regs->CR1 = 0;
  port->regs->CR2 = 0;
  port->regs->CR3 = 0;

  port->regs->PRESC = 0U;
  port->regs->BRR = (port->clock_hz + port->baud_rate / 2U) / port->baud_rate;

  if (port->regs == USART1)
    NVIC_SetPriority(port->irqn, USART1_PRIORITY);
  if (port->regs == USART3)
    NVIC_SetPriority(port->irqn, USART3_PRIORITY);

  NVIC_ClearPendingIRQ(port->irqn);
  NVIC_EnableIRQ(port->irqn);

  port->regs->CR1 =
      USART_CR1_TE | USART_CR1_RE | USART_CR1_UE | USART_CR1_RXNEIE_RXFNEIE;
}

void usart_handle_irq(usart_t *port) {
  const uint32_t status = port->regs->ISR;

  if (status & (USART_ISR_FE | USART_ISR_NE | USART_ISR_ORE)) {
    port->regs->ICR = USART_ICR_FECF | USART_ICR_NECF | USART_ICR_ORECF;
  }

  if (status & USART_ISR_RXNE_RXFNE) {
    uint8_t byte = (uint8_t)port->regs->RDR;
    if (atomic_load_explicit(&port->rx->count, memory_order_acquire) < BUFFER_SIZE)
      enqueue(port->rx, byte);
  }

  // Send the next queued byte.
  if ((status & USART_ISR_TXE_TXFNF) && (port->regs->CR1 & USART_CR1_TXEIE_TXFNFIE)) {
    uint32_t count =
        atomic_load_explicit(&port->tx->count, memory_order_acquire);

    if (count != 0U) {
      uint8_t byte;
      read_from_buf(port->tx, &byte, 1U);
      port->regs->TDR = byte;
    }

    if (atomic_load_explicit(&port->tx->count, memory_order_acquire) == 0U) {
      port->regs->CR1 &= ~USART_CR1_TXEIE_TXFNFIE;
    }
  }
}

bool usart_write(usart_t *port, const uint8_t *data, uint32_t len) {
  uint32_t primask = __get_PRIMASK();
  __disable_irq();

  uint32_t count = atomic_load_explicit(&port->tx->count, memory_order_acquire);

  if (len > BUFFER_SIZE - count) {
    __set_PRIMASK(primask);
    return false;
  }

  for (uint32_t i = 0; i < len; ++i) {
    enqueue(port->tx, data[i]);
  }

  if (len != 0U) {
    port->regs->CR1 |= USART_CR1_TXEIE_TXFNFIE;
  }

  __set_PRIMASK(primask);
  return true;
}

bool usart_read(usart_t *port, uint8_t *data, uint32_t len) {
  uint32_t primask = __get_PRIMASK();
  __disable_irq();

  uint32_t available =
      atomic_load_explicit(&port->rx->count, memory_order_acquire);

  if (len > available) {
    __set_PRIMASK(primask);
    return false;
  }

  if (len != 0U) {
    read_from_buf(port->rx, data, len);
  }

  __set_PRIMASK(primask);
  return true;
}