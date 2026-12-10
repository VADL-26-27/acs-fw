#include "sts3215_transport.h"
#include "usart_board.h"

#include <string.h>

// Protocol files imported from Mowibox/stm32-sts3215-lib at
// a6be53c1496c399319384c6f9c9fdc7070b7d06d under Apache-2.0.
int sts3215_transport_write(uint8_t id, uint8_t reg, const uint8_t *data,
                            uint8_t data_len) {
  if (data == NULL)
    return STS3215_ERR_NULL_PTR;
  if (id > STS3215_ID_MAX || data_len == 0U ||
      data_len > STS3215_SYNC_DATA_MAX_LEN)
    return STS3215_ERR_INVALID_PARAM;

  STS3215_SyncEntry_t entry = { .id = id };
  memcpy(entry.data, data, data_len);

  // A single SYNC_WRITE entry adds the register, data length, and servo ID.
  uint8_t frame[STS3215_PACKET_OVERHEAD + 3U + STS3215_SYNC_DATA_MAX_LEN];
  int16_t frame_len =
      STS3215_BuildSyncWrite(frame, sizeof(frame), reg, data_len, &entry, 1U);
  if (frame_len < 0)
    return frame_len;

  if (!usart_write(&uart6, frame, (uint32_t)frame_len))
    return STS3215_TRANSPORT_ERR_TX_FULL;

  return STS3215_OK;
}
