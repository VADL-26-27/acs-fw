#include "stm32f413xx.h"

#include "hardware.h"
#include "flight_state_logic.h"
#include "imu.h"
#include "vn_kalman.h"
#include "timer.h"
#include "usart_board.h"
#include "latch.h"
#include "spi_board.h"
#include "log.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include "acs_single.h"
#include "acs_single_types.h"
#include "servo.h"

#define HIL_TEST 1

#define IMU_FREQ_HZ      100U
#define ACS_FREQ_HZ       20U
#define ACS_LOOP_DIVIDER (IMU_FREQ_HZ / ACS_FREQ_HZ)

#define FT_TO_M          0.3048f
#define G_TO_MPS2        9.80665f

_Static_assert(
    IMU_FREQ_HZ % ACS_FREQ_HZ == 0U,
    "ACS frequency must divide IMU frequency"
);

static uint32_t acs_loop_counter = 0U;

#if HIL_TEST
#define IMU_UART (&uart2)
#else
#define IMU_UART (&uart1)
#endif

const char imu_command[] = "$VNWRG,75,2,8,05,0128,0020*XX\r\n";

uint8_t imu_packet[PACKET_SIZE];
IMUState state;
vn_kf_t kalman_filter;

static ACSSingleState acs_state;
static ACSSingleParams acs_params;
static volatile uint32_t acs_exec_time_ms = 0U;
static volatile uint32_t acs_max_exec_time_ms = 0U;
static volatile uint32_t acs_exec_count = 0U;
static volatile uint32_t acs_overrun_count = 0U;

static float maxAltitude;

State current_flight_state = STANDBY;
uint8_t synced;

uint32_t delay = 2000U;
bool on = false;
uint32_t switch_on;
uint8_t packet_count = 0;

uint8_t green = 0;
uint32_t led_delay = 200U;
uint32_t last_time = 0;

static bool imu_started = false;

#if !HIL_TEST
static uint32_t last_imu_command_ms;
static bool dump_active;
static bool dump_queued;
#endif

Servo acs_servo = {
    .id = 1,
    .zero_offset = 180.0f,
    .inverted = false,
    .min_angle = 0.0f,
    .max_angle = 360.0f,
};

volatile int servo_status;

static void oscillate_led(uint8_t osc) {
  uint32_t now = now_ms();

  if (osc && (uint32_t)(now - last_time) >= led_delay) {
    green = !green;

    if (green) {
      GPIOA->BSRR = (1U << 16); // PA0 low = LED on
    } else {
      GPIOA->BSRR = (1U << 0); // PA0 high = LED off
    }

    last_time = now;
  }
}

#if !HIL_TEST
static bool dump_send(const uint8_t *data, uint32_t length) {
  return usart_write(&uart2, data, length);
}

static void poll_dump(void) {
  /* Discard commands sent during the binary stream. */
  uint8_t byte;
  for (uint32_t i = 0; i < BUFFER_SIZE && usart_read(&uart2, &byte, 1U); ++i) {
  }
  if (!dump_queued)
    dump_queued = logger_dump_poll(dump_send);
  if (!dump_queued || atomic_load(&uart2.tx->count) != 0U ||
      !(uart2.regs->SR & USART_SR_TC))
    return;

  /* USART1 RX IRQ is disabled. Drop queued bytes and clear hardware errors. */
  init_buf(uart1.rx);
  (void)uart1.regs->SR;
  (void)uart1.regs->DR;
  synced = 0;
  NVIC_ClearPendingIRQ(uart1.irqn);
  NVIC_EnableIRQ(uart1.irqn);
  dump_active = false;
}

static void poll_log_commands(void) {
  static char command[16];
  static uint32_t length;
  static bool overflow;
  static const char *reply;

  if (reply != NULL) {
    if (!usart_write(&uart2, (const uint8_t *)reply, strlen(reply)))
      return;
    reply = NULL;
  }

  uint8_t byte;
  for (uint32_t i = 0; i < sizeof(command) && usart_read(&uart2, &byte, 1U);
       ++i) {
    if (byte != '\n') {
      if (length < sizeof(command))
        command[length++] = (char)byte;
      else
        overflow = true;
      continue;
    }

    if (length != 0U && command[length - 1U] == '\r')
      --length;

    bool on_ground =
        current_flight_state == STANDBY || current_flight_state == LANDED;
    if (!overflow && length == 10U && memcmp(command, "LOG STATUS", 10U) == 0) {
      reply = logger_status_reply();
    } else if (!overflow && length == 9U &&
               memcmp(command, "LOG CLEAR", 9U) == 0) {
      reply = on_ground && logger_request_clear() ? "LOG CLEARING\r\n"
                                                  : "LOG CLEAR REFUSED\r\n";
    } else if (!overflow && length == 8U &&
               memcmp(command, "LOG DUMP", 8U) == 0) {
      if (on_ground && logger_request_dump()) {
        NVIC_DisableIRQ(uart1.irqn);
        dump_active = true;
        dump_queued = false;
      } else {
        reply = "\r\nLOG DUMP REFUSED\r\n";
      }
    }
    else if (!overflow && length == 7U && memcmp(command, "VERSION", 7U) == 0) {
      reply = "Subscale v1.0 Flight Ready\r\n";
    }
    length = 0;
    overflow = false;
    if (reply != NULL || dump_active)
      return;
  }
}
#endif

static bool acs_loop_ready(void)
{
    if (++acs_loop_counter < ACS_LOOP_DIVIDER)
        return false;

    acs_loop_counter = 0U;
    return true;
}

int main(void) {
  vn_kf_init(&kalman_filter, 0.5f, 0.01f, 0.5f);
  acs_single_init_state(&acs_state);
  acs_single_default_params(&acs_params);
  hardwareInit();
  board_usart_init();
  board_spi_init();
  servo_init(&acs_servo);
  servo_enable(&acs_servo);
  servo_status = servo_set_position(&acs_servo, acs_servo.zero_offset);

#if !HIL_TEST
  usart_write(&uart1, (const uint8_t *)imu_command, sizeof(imu_command) - 1U);
  delay_ms(500U);
  last_imu_command_ms = now_ms();
#endif

  logger_init(&flash);

  while (1) {
    if ((deployed) && (now_ms() - deployed_time >= LATCH_HOLD_TIME)) {
      set_latch_low(GPIOB, SW_2);
      set_latch_low(GPIOA, SW_3);
      deployed = 0;
    }

    oscillate_led(oscillate);
    spi_poll(&spi1);
    flash_poll(&flash);

#if !HIL_TEST
    if (dump_active) {
      poll_dump();
      continue;
    }
#endif

    while (1) {
      // Search for the packet header
      if (!synced) {
        if (!usart_read(IMU_UART, &imu_packet[0], 1U)) {
          break; // No more bytes available.
        }

        if (imu_packet[0] != 0xFA) {
          continue;
        }

        synced = 1;
      }

      // Read the remaining packet once all its bytes are available.
      if (!usart_read(IMU_UART, &imu_packet[1], PACKET_SIZE - 1U)) {
        break; // Preserve synced until more bytes arrive.
      }

      synced = 0;

      if (validate_packet(imu_packet)) {
        imu_started = true;
        updateState(imu_packet, &state, &kalman_filter);

        if (state.altitude > maxAltitude)
          maxAltitude = state.altitude;

        State previous = current_flight_state;
        FlightState_Update(&current_flight_state, state.altitude,
                           state.velocity, state.acceleration, maxAltitude);

        IMURecord record = {
            .timestamp_ms = now_ms(),
            .postKf = state,
            .flightState = current_flight_state,
        };
        parsePacket(imu_packet, &record.rawPacket);

        if (previous == STANDBY && current_flight_state == LAUNCH)
          logger_start();

        if (current_flight_state == MECO && acs_loop_ready()) {
            ACSSingleMeasurement acs_measurement = {
                .t            = (float)record.timestamp_ms * 0.001f,
                .h            = state.altitude * FT_TO_M,
                .v            = state.velocity * FT_TO_M,
                .p            = record.rawPacket.gx,
                .accel        = state.acceleration * G_TO_MPS2,
                .delta_s      = 0.0f,
                .motor_cutoff = true,
                .fault        = false,
            };

            ACSRecord acs_record = {
                .timestamp_ms = now_ms(),
                .acsMeasurement = acs_measurement,
            };

            uint32_t start = now_ms();

            acs_record.acsOutput = acs_single_step(
                &acs_record.acsMeasurement,
                &acs_state,
                &acs_params,
                &acs_record.acsInfo
            );

            acs_exec_time_ms = now_ms() - start;
            acs_exec_count++;

            if (acs_exec_time_ms > acs_max_exec_time_ms)
                acs_max_exec_time_ms = acs_exec_time_ms;

            if (acs_exec_time_ms >= (1000U / ACS_FREQ_HZ))
                acs_overrun_count++;

            servo_status = servo_set_position(&acs_servo, acs_record.acsOutput.d_cmd + acs_servo.zero_offset);

            logger_push_acs(&acs_record);
        }

        if (current_flight_state == STANDBY) {
          logger_push_ground(&record);
        } else if (previous != LANDED) {
          logger_push_flight(&record);
          if (current_flight_state == LANDED)
            logger_finish();
        }
      }
    }

#if !HIL_TEST
    poll_log_commands();
    if (dump_active)
      continue;
#endif

    logger_poll();

#if !HIL_TEST
    uint32_t now = now_ms();

    if (!imu_started && (uint32_t)(now - last_imu_command_ms) >= 1000U) {
      if (usart_write(&uart1, (const uint8_t *)imu_command,
                      sizeof(imu_command) - 1U)) {
        last_imu_command_ms = now;
      }
    }
#endif
  }
}