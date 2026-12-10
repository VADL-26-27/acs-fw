#ifndef SPI_BOARD_H_
#define SPI_BOARD_H_

#include "encoder.h"
#include "spi.h"
#include "flash_mem.h"

extern spi_t spi1;
extern spi_t spi3;
extern flash_t flash;
extern const encoder_t encoders[NUM_ENCODERS];
void board_spi_init(void);
#endif // SPI_BOARD_H_