#ifndef STS3215_TRANSPORT_H_
#define STS3215_TRANSPORT_H_

#include "sts3215_protocol.h"

enum { STS3215_TRANSPORT_ERR_TX_FULL = -8 };

// After board_usart_init(), queue a reply-free register write to one servo.
// Returns STS3215_OK when queued, a protocol error, or
// STS3215_TRANSPORT_ERR_TX_FULL when the queue has insufficient space.
int sts3215_transport_write(uint8_t id, uint8_t reg, const uint8_t *data,
                            uint8_t data_len);

#endif // STS3215_TRANSPORT_H_
