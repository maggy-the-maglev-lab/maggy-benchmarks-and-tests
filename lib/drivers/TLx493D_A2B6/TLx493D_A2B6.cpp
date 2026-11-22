/*
 * TLx493D-A2B6 3D magnetic sensor driver (I2C) for Teensy/Arduino.
 *
 * Author: Theodor Johansson (tajohans@ntnu.no)
 *
 * Start-up sequence and register layout follow Infineon's XENSIV TLx493D Arduino library:
 *   https://github.com/Infineon/arduino-xensiv-3d-magnetic-sensor-tlx493d
 *   Copyright (c) 2024 Infineon Technologies AG
 */

#ifndef MATLAB_MEX_FILE

/*  Includes ------------------------------------------------------------*/
#include "TLx493D_A2B6.h"
#include "TLx493D_A2B6_Hal.h"
#include "TLx493D_A2B6_Registers.h"

namespace TLx493D_A2B6 {

/*  Functions definitions -----------------------------------------------*/

// Initialize sensor for I2C communication
Status init_sensor(const Sensor *sensor) {
  Status  status;
  uint8_t rx[NUM_REGISTERS];

  // Initialize I2C port
  TLX493D_A2B6_HAL::init_i2c();

  // 1-byte read mode first, so that the reads below start at register 00H
  uint8_t mod1 = set_field(MOD1::PR, 1) | set_field(MOD1::INT, 1) | set_field(MOD1::MODE, PowerMode::LOW_POWER);
  mod1 |= set_field(MOD1::FP, fuse_parity_bit(mod1, 0x00));

  status = write_registers(MOD1::ADDRESS, &mod1, 1);
  if (status != Status::OK) {
    return status;
  }

  // Read every register, for the factory settings
  status = read_registers(rx, NUM_REGISTERS);
  if (status != Status::OK) {
    return status;
  }

  // Full range, collision avoidance enabled, and the I2C address left at A0.
  uint8_t config =
    set_field(CONFIG::DT, sensor->temperature_measurement) | set_field(CONFIG::TRIG, trigger_bits(sensor->power_mode));
  config |= set_field(CONFIG::CP, config_parity_bit(config));

  const uint8_t mod2 = rx[MOD2::ADDRESS] & (uint8_t)~fieldmask(MOD2::PRD);

  mod1 = set_field(MOD1::PR, 1) | set_field(MOD1::INT, 1) | set_field(MOD1::MODE, sensor->power_mode);
  mod1 |= set_field(MOD1::FP, fuse_parity_bit(mod1, mod2));

  const uint8_t tx[] = {config, mod1, rx[RES::ADDRESS], mod2};
  static_assert(sizeof(tx) == MOD2::ADDRESS - CONFIG::ADDRESS + 1, "tx must cover CONFIG to MOD2");

  status = write_registers(CONFIG::ADDRESS, tx, sizeof(tx));
  if (status != Status::OK) {
    return status;
  }

  status = read_registers(rx, NUM_REGISTERS);
  if (status != Status::OK) {
    return status;
  }
  if (get_field(DIAG::FF, rx[DIAG::ADDRESS]) == 0 || get_field(DIAG::CF, rx[DIAG::ADDRESS]) == 0) {
    return Status::PARITY_ERROR;
  }

  TLX493D_A2B6_HAL::delay_ms(FIRST_MEASUREMENT_DELAY_MS);

  return Status::OK;
}

// Read the results
// Collision avoidance keeps the sensor from updating the results during a read, so the axes are from one
// measurement. PD0 and PD3 are not checked: in master controlled mode, the next measurement has already started
// when Diag is read.
Status get_magfield_mT(Reading *reading) {
  uint8_t rx[MAGFIELD_READ_LENGTH];

  const Status status = read_registers(rx, MAGFIELD_READ_LENGTH);
  if (status != Status::OK) {
    return status;
  }

  if (get_field(DIAG::P, rx[DIAG::ADDRESS]) != bus_parity_bit(rx)) {
    return Status::PARITY_ERROR;
  }
  if (get_field(DIAG::T, rx[DIAG::ADDRESS]) != 0) {
    return Status::TEST_MODE;
  }

  // Convert to [mT] units
  reading->x_mT        = code_mT(rx_bx(rx));
  reading->y_mT        = code_mT(rx_by(rx));
  reading->z_mT        = code_mT(rx_bz(rx));
  reading->frame_count = rx_frame_count(rx);

  return Status::OK;
}


Status read_registers(uint8_t *data, uint8_t length) {
  return TLX493D_A2B6_HAL::read(ADDRESS, data, length) ? Status::OK : Status::NO_RESPONSE;
}


Status write_registers(uint8_t first_register, const uint8_t *data, uint8_t length) {
  uint8_t frame[1 + NUM_REGISTERS];

  // Longer than the register map
  if (length > NUM_REGISTERS) {
    return Status::NO_RESPONSE;
  }

  frame[0] = first_register;
  for (uint8_t i = 0; i < length; ++i) {
    frame[1 + i] = data[i];
  }
  return TLX493D_A2B6_HAL::write(ADDRESS, frame, 1 + length) ? Status::OK : Status::NO_RESPONSE;
}

} // namespace TLx493D_A2B6

#endif
