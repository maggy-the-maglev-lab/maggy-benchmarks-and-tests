/*
 * TLV493D-A1B6 3D magnetic sensor driver (I2C) for Teensy/Arduino.
 *
 * Author: Theodor Johansson (tajohans@ntnu.no)
 *
 * Start-up sequence and register layout follow Infineon's TLV493D-A1B6 Arduino library:
 *   https://github.com/Infineon/TLV493D-A1B6-3DMagnetic-Sensor
 *   Copyright (c) 2018 Infineon Technologies AG
 */

#ifndef MATLAB_MEX_FILE

/*  Includes ------------------------------------------------------------*/
#include "TLV493D.h"
#include "TLV493D_Hal.h"
#include "TLV493D_Registers.h"

namespace TLV493D {

// Address to reset every sensor on the I2C bus
constexpr uint8_t GENERAL_CALL_ADDRESS = 0x00;


/*  Functions definitions -----------------------------------------------*/

// Initialize sensor for I2C communication
Status init_sensor(const Sensor *sensor) {
  Status  status;
  uint8_t rx[NUM_READ_REGISTERS];
  uint8_t tx[NUM_WRITE_REGISTERS];

  // Initialize I2C port
  TLV493D_HAL::init_i2c();

  // Reset. The datasheet asks for this I2C reset after power-up
  const uint8_t reset = 0xFF;
  TLV493D_HAL::write(GENERAL_CALL_ADDRESS, &reset, 1);
  TLV493D_HAL::delay_ms(RESET_DELAY_MS);

  // Read every register, for the factory settings
  status = read_registers(rx, NUM_READ_REGISTERS);
  if (status != Status::OK) {
    return status;
  }

  // Configuration (MOD1 and MOD2 write registers), with the factory settings in the reserved bits.
  const Mode_Bits mode = mode_bits(sensor->power_mode);

  tx[RES1::ADDRESS] = 0x00;
  tx[MOD1::ADDRESS] = set_field(MOD1::RES, get_field(FACTSET1::RES, rx[FACTSET1::ADDRESS])) |
                      set_field(MOD1::FAST, mode.fast) | set_field(MOD1::LOW_POWER, mode.low_power);
  tx[RES2::ADDRESS] = set_field(RES2::RES, get_field(FACTSET2::RES, rx[FACTSET2::ADDRESS]));
  tx[MOD2::ADDRESS] = set_field(MOD2::T, sensor->temperature_measurement) | set_field(MOD2::LP, mode.lp) |
                      set_field(MOD2::PT, 1) | set_field(MOD2::RES, get_field(FACTSET3::RES, rx[FACTSET3::ADDRESS]));

  // With the parity test enabled (PT), the sensor checks P on every write
  tx[MOD1::ADDRESS] |= set_field(MOD1::P, parity_bit(tx));

  status = write_registers(tx);
  if (status != Status::OK) {
    return status;
  }

  // Delay until the first measurement should be ready, so a read after this doesn't error
  TLV493D_HAL::delay_ms(FIRST_MEASUREMENT_DELAY_MS);

  return Status::OK;
}

Status get_magfield_mT(Reading *reading) {
  uint8_t rx[MAGFIELD_READ_LENGTH];

  const Status status = read_registers(rx, MAGFIELD_READ_LENGTH);
  if (status != Status::OK) {
    return status;
  }

  if (!rx_measurement_finished(rx)) {
    return Status::CONVERSION_RUNNING;
  }

  // Convert to [mT] units
  reading->x_mT        = code_mT(rx_bx(rx));
  reading->y_mT        = code_mT(rx_by(rx));
  reading->z_mT        = code_mT(rx_bz(rx));
  reading->frame_count = rx_frame_count(rx);

  return Status::OK;
}


Status read_registers(uint8_t *data, uint8_t length) {
  return TLV493D_HAL::read(ADDRESS, data, length) ? Status::OK : Status::NO_RESPONSE;
}


Status write_registers(const uint8_t data[NUM_WRITE_REGISTERS]) {
  return TLV493D_HAL::write(ADDRESS, data, NUM_WRITE_REGISTERS) ? Status::OK : Status::NO_RESPONSE;
}

} // namespace TLV493D

#endif
