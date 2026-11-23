/*
 * TLV493D-A1B6 3D magnetic sensor driver (I2C) for Teensy/Arduino.
 *
 * Author: Theodor Johansson (tajohans@ntnu.no)
 *
 * Start-up sequence and register layout follow Infineon's TLV493D-A1B6 Arduino library:
 *   https://github.com/Infineon/TLV493D-A1B6-3DMagnetic-Sensor
 *   Copyright (c) 2018 Infineon Technologies AG
 */

#ifndef TLV493D_H
#define TLV493D_H

#include <stdint.h>

namespace TLV493D {

/*  Sensor configuration ------------------------------------------------*/

/* Power mode (FAST and LOW in MOD1, LP in MOD2)
From the datasheet (table 9) and Infineon's library:
POWER_DOWN        = No measurements. Default after power-up
FAST              = Continuous measurements, up to 3.3 kHz
LOW_POWER         = One measurement every 10 ms (100 Hz)
ULTRA_LOW_POWER   = One measurement every 100 ms (10 Hz)
MASTER_CONTROLLED = One measurement after every read-out, up to 3.3 kHz
*/
enum class PowerMode : uint8_t {
  POWER_DOWN,
  FAST,
  LOW_POWER,
  ULTRA_LOW_POWER,
  MASTER_CONTROLLED,
};

/* Temperature measurement (T in MOD2)
From the datasheet:
Optionally, the temperature is determined as well after the three HALL channels.
0h = Enabled, Default
1h = Disabled
*/
enum class TemperatureMeasurement : uint8_t {
  ENABLED  = 0x0,
  DISABLED = 0x1,
};


/*  Configuration -------------------------------------------------------*/

// I2C port and clock.
#define TLV493D_I2C_PORT Wire
constexpr uint32_t I2C_CLOCK_HZ = 400'000;
// constexpr uint32_t I2C_CLOCK_HZ = 1'000'000;

// 7-bit I2C address
constexpr uint8_t ADDRESS = 0x5E;

// Wait after the reset [ms]
constexpr uint32_t RESET_DELAY_MS = 5;

// Wait after the configuration for the first measurement [ms]
constexpr uint32_t FIRST_MEASUREMENT_DELAY_MS = 10;

// Number of read and write registers
constexpr uint8_t NUM_READ_REGISTERS  = 10;
constexpr uint8_t NUM_WRITE_REGISTERS = 4;

// Bytes read by get_magfield_mT(): read registers 0H-6H. In master controlled mode
// the next measurement only starts once the last result (6H) has been read.
constexpr uint8_t MAGFIELD_READ_LENGTH = 7;


/*  Types ---------------------------------------------------------------*/

// Per-sensor configuration
struct Sensor {
  PowerMode              power_mode;
  TemperatureMeasurement temperature_measurement;
};

/*  One X/Y/Z reading. All three axes come from the same measurement.  */
struct Reading {
  double  x_mT;
  double  y_mT;
  double  z_mT;
  uint8_t frame_count; // FRM of the measurement: advances by 1 (mod 4) per measurement
};


/*  Status --------------------------------------------------------------*/

// Result of a driver call
enum class Status : uint8_t {
  OK                 = 0x0,
  NO_RESPONSE        = 0x1, // Sensor did not acknowledge, or sent fewer bytes than requested
  CONVERSION_RUNNING = 0x2, // Read during a measurement (CH not 0), the axes may be from different ones
};

static inline const char *status_name(Status status) {
  switch (status) {
  case Status::OK:
    return "OK";
  case Status::NO_RESPONSE:
    return "NO_RESPONSE";
  case Status::CONVERSION_RUNNING:
    return "CONVERSION_RUNNING";
  }
  return "UNKNOWN";
}


/*  Functions prototypes ------------------------------------------------*/

// Reset the sensor, configure it and start it in sensor->power_mode
Status init_sensor(const Sensor *sensor);

// Read the X, Y and Z results [mT]. `reading` is only written when the returned status is OK.
// In master controlled mode, the read also starts the next measurement.
Status get_magfield_mT(Reading *reading);

// Direct register access. A read always starts at read register 0H, and a write at write register 0H.
Status read_registers(uint8_t *data, uint8_t length);
Status write_registers(const uint8_t data[NUM_WRITE_REGISTERS]);

} // namespace TLV493D

#endif // TLV493D_H
