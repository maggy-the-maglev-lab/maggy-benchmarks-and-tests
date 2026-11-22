/*
 * TLx493D-A2B6 3D magnetic sensor driver (I2C) for Teensy/Arduino.
 *
 * Covers the 2nd generation TLI493D-A2B6 and TLE493D-A2B6, which share the register map. The TLE493D-W2B6
 * adds wake-up registers that change the configuration parity, and is not covered.
 *
 * Author: Theodor Johansson (tajohans@ntnu.no)
 *
 * Start-up sequence and register layout follow Infineon's XENSIV TLx493D Arduino library:
 *   https://github.com/Infineon/arduino-xensiv-3d-magnetic-sensor-tlx493d
 *   Copyright (c) 2024 Infineon Technologies AG
 */

#ifndef TLX493D_A2B6_H
#define TLX493D_A2B6_H

#include <stdint.h>

namespace TLx493D_A2B6 {

/*  Sensor configuration ------------------------------------------------*/

/* Power mode (MODE in MOD1)
From Infineon's library:
LOW_POWER         = Measurements at a fixed rate, PRD in MOD2 (kept at the fast rate)
MASTER_CONTROLLED = One measurement after every read-out (TRIG in CONFIG)
FAST              = Continuous measurements
*/
enum class PowerMode : uint8_t {
  LOW_POWER         = 0x0,
  MASTER_CONTROLLED = 0x1,
  FAST              = 0x3,
};

/* Temperature measurement (DT in CONFIG)
0h = Enabled
1h = Disabled
*/
enum class TemperatureMeasurement : uint8_t {
  ENABLED  = 0x0,
  DISABLED = 0x1,
};


/*  Configuration -------------------------------------------------------*/

// I2C port and clock
#define TLX493D_A2B6_I2C_PORT Wire
constexpr uint32_t I2C_CLOCK_HZ = 1'000'000;

// 7-bit I2C address of the A0 variant
constexpr uint8_t ADDRESS = 0x35;

// Wait after the configuration for the first measurement [ms]
constexpr uint32_t FIRST_MEASUREMENT_DELAY_MS = 10;

// Number of registers, 00H-16H
constexpr uint8_t NUM_REGISTERS = 23;

// Bytes read by get_magfield_mT(): registers 00H-06H, which hold Bx, By, Bz, Temp and Diag
constexpr uint8_t MAGFIELD_READ_LENGTH = 7;


/*  Types ---------------------------------------------------------------*/

// Per-sensor configuration
struct Sensor {
  PowerMode              power_mode;
  TemperatureMeasurement temperature_measurement;
};

// One X/Y/Z reading
struct Reading {
  double  x_mT;
  double  y_mT;
  double  z_mT;
  uint8_t frame_count; // FRM of the measurement, advances by 1 (mod 4) per measurement
};


/*  Status --------------------------------------------------------------*/

// Result of a driver call
enum class Status : uint8_t {
  OK           = 0x0,
  NO_RESPONSE  = 0x1, // Sensor did not acknowledge, or sent fewer bytes than requested
  PARITY_ERROR = 0x2, // P does not match the results, or the sensor rejected the configuration (FF or CF clear)
  TEST_MODE    = 0x3, // T set in Diag, the results are not measurements
};

static inline const char *status_name(Status status) {
  switch (status) {
  case Status::OK:
    return "OK";
  case Status::NO_RESPONSE:
    return "NO_RESPONSE";
  case Status::PARITY_ERROR:
    return "PARITY_ERROR";
  case Status::TEST_MODE:
    return "TEST_MODE";
  }
  return "UNKNOWN";
}


/*  Functions prototypes ------------------------------------------------*/

// Configure the sensor and start it in sensor->power_mode
Status init_sensor(const Sensor *sensor);

// Read the X, Y and Z results [mT]. `reading` is only written when the returned status is OK.
// In master controlled mode, the read also starts the next measurement.
Status get_magfield_mT(Reading *reading);

// Direct register access. In 1-byte read mode a read always starts at register 00H.
Status read_registers(uint8_t *data, uint8_t length);
Status write_registers(uint8_t first_register, const uint8_t *data, uint8_t length);

} // namespace TLx493D_A2B6

#endif // TLX493D_A2B6_H
