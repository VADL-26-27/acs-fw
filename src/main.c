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
#include "encoder.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include "servo.h"
#include "fin_health.h"

#define HIL_TEST 0 // 1 -> running HIL
#define SERVO_CALIBRATE 0 // 1 -> running calibration
#define FIN_FAULT_TOLERANCE 0 // 1 -> running fin fault tolerance

#if HIL_TEST
#define IMU_UART (&uart2)
#else
#define IMU_UART (&uart1)
#endif

const char imu_command[] = "$VNWRG,75,2,8,05,0108,0020*XX\r\n";

uint8_t imu_packet[PACKET_SIZE];
IMUState state;
vn_kf_t kalman_filter;

static float maxAltitude;

State current_flight_state = STANDBY;
uint8_t synced;

uint32_t delay = 2000U;
bool on = false;
uint32_t switch_on;
uint8_t packet_count = 0;

uint8_t blink = 0;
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
    .zero_offset = 135.0f + 45.0f * SERVO_GEAR_RATIO, // center = mid-travel
    .inverted = true,
    .min_angle = 0.0f,
    .max_angle = 90.0f * SERVO_GEAR_RATIO + 0.5f, // fin limit 90 deg, small margin
};

volatile int servo_status;
static float fin_cmd = 0.0f;
static uint8_t encoder_fresh;



static void oscillate_led(uint8_t osc) {
  uint32_t now = now_ms();

  if (osc && (uint32_t)(now - last_time) >= led_delay) {
    last_time = now;
    if ((osc & 1U)) {
      blink_led(&blink, GPIOB, 7U);
    }
    else if (osc & (1U << 1)) {
      alternate_leds(&blink, GPIOB, GPIOB, 6U, 7U);
    }
    else if (osc & (1U << 2)) {
      GPIOB->BSRR = (1U << (7 + 16)); // low = LED off
      blink_led(&blink, GPIOB, 6U);
    }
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
      reply = "acs-firmware-v1-1\r\n";
    }
    length = 0;
    overflow = false;
    if (reply != NULL || dump_active)
      return;
  }
}
#endif

int main(void) {

  // INITIALIZATIONS
  hardwareInit();
  delay_ms(500U);
  vn_kf_init(&kalman_filter, 0.5f, 0.01f, 0.5f);
  delay_ms(500U);
  board_usart_init();
  delay_ms(500U);
  board_spi_init();
  delay_ms(500U);

  // put servo in 45 degree position (middle of turn) and reflash with this enabled
#if SERVO_CALIBRATE
  (void)servo_disable(&acs_servo); // torque off; never commands a move
  delay_ms(500U);

  const uint8_t unlock = 0U, calib = 128U, lock = 1U;
  (void)sts3215_transport_write(1, 0x37U, &unlock, 1U);
  delay_ms(100U);
  (void)sts3215_transport_write(1, STS3215_REG_TORQUE_SWITCH, &calib, 1U);
  delay_ms(100U);
  (void)sts3215_transport_write(1, 0x37U, &lock, 1U);
  delay_ms(100U);
  GPIOA->BSRR = (1U << 0); // LED off = done
  while (1) {
  }
#endif
  servo_init(&acs_servo);
  delay_ms(500U);
  servo_enable(&acs_servo);
  delay_ms(500U);
  servo_set_output_angle(&acs_servo, fin_cmd);
  delay_ms(500U);
  encoder_init();
  delay_ms(500U);
  zero_encoders();
  delay_ms(500U);

#if !HIL_TEST
  usart_write(&uart1, (const uint8_t *)imu_command, sizeof(imu_command) - 1U);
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

      // PARSER
      if (validate_packet(imu_packet)) {
        imu_started = true;

        // EKF
        updateState(imu_packet, &state, &kalman_filter);

        // FSM
        if (state.altitude > maxAltitude)
          maxAltitude = state.altitude;
        State previous = current_flight_state;
        FlightState_Update(&current_flight_state, state.altitude,
                           state.velocity, state.acceleration, maxAltitude);
#if FIN_FAULT_TOLERANCE
        // verify fin health
        // if (fin_fault() == FIN_OK) {
        //   if (current_flight_state == ACTUATE) {
        //     fin_cmd = 90.0f;
        //     servo_status = servo_set_output_angle(&acs_servo, fin_cmd);
        //   }
        //   if (current_flight_state == RETRACT) {
        //     fin_cmd = 0.0f;
        //     servo_status = servo_set_output_angle(&acs_servo, fin_cmd);
        //   }
        // }
#endif

        // CONTROLLER
        if (current_flight_state == ACTUATE) {
          fin_cmd = 90.0f;
          servo_status = servo_set_output_angle(&acs_servo, fin_cmd);
        }
        if (current_flight_state == RETRACT) {
          fin_cmd = 0.0f;
          servo_status = servo_set_output_angle(&acs_servo, fin_cmd);
        }

        // LOG
        IMURecord record = {
            .timestamp_ms = now_ms(),
            .postKf = state,
            .fin_cmd_deg = fin_cmd,
            .flightState = current_flight_state,
        };

        // no encoder_fresh check gate
        for (uint32_t i = 0; i < NUM_ENCODERS; ++i)
          record.encoder_deg[i] = encoder_pos[i];

        // if including the encoder_fresh check
        // for (uint32_t i = 0; i < NUM_ENCODERS; ++i)
        //   record.encoder_deg[i] =
        //       (encoder_fresh & (1U << i)) ? encoder_pos[i] : NAN;
        parsePacket(imu_packet, &record.rawPacket);

        if (previous == STANDBY && current_flight_state == LAUNCH)
          logger_start();
        if (current_flight_state == STANDBY) {
          logger_push_ground(&record);
        } else if (previous != LANDED) {
          logger_push_flight(&record);
          if (current_flight_state == LANDED)
            logger_finish();
        }
      }
    }

    encoder_fresh = read_encoders();
  
#if FIN_FAULT_TOLERANCE
    // if (current_flight_state != STANDBY) {
    //   float enc[3];
    //   for (uint32_t i = 0; i < 3U; ++i)
    //     enc[i] = (encoder_fresh & (1U << i)) ? encoder_pos[i] : NAN;
    //   fin_respond(fin_check(enc, fin_cmd, now_ms()), &acs_servo);
    // }
#endif
    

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