/*
 * TMAG5170 3D linear Hall-effect sensor driver (SPI) for Teensy/Arduino.
 *
 * Author: Theodor Johansson (tajohans@ntnu.no)
 *
 * Ported from the Zephyr RTOS TMAG5170 driver:
 *   https://github.com/zephyrproject-rtos/zephyr/tree/main/drivers/sensor/ti/tmag5170
 *   Copyright (c) 2023 Michal Morsisko
 *   SPDX-License-Identifier: Apache-2.0
 */

#ifndef MATLAB_MEX_FILE

/*  Includes ------------------------------------------------------------*/
#include "TMAG5170.h"
#include "TMAG5170_Hal.h"
#include "TMAG5170_Registers.h"


/*  Private functions prototypes ----------------------------------------*/
static TMAG5170_Status TMAG5170_Transfer(uint8_t cs_pin, uint8_t tx[4], uint8_t rx[4]);

static constexpr bool
TMAG5170_conversion_triggered_by_SPI(TMAG5170_Operating_Mode operating_mode, TMAG5170_Trigger_Mode trigger_mode) {
  return operating_mode == TMAG5170_Operating_Mode::ACTIVE_TRIGGER && trigger_mode == TMAG5170_Trigger_Mode::SPI;
}

#endif


/*  Functions definitions -----------------------------------------------*/
#ifndef MATLAB_MEX_FILE

/* Initialize sensor for SPI communication

Note that any fields not explicitly set will default to 0
*/
template <typename Revision> TMAG5170_Status TMAG5170_InitSensor(TMAG5170_Sensor<Revision> *sensor, uint8_t cs_pin) {
  TMAG5170_Status status;
  uint16_t        reg;

  // Initialize chip-select line and SPI port
  sensor->cs_pin = cs_pin;
  TMAG5170_Hal_InitSpi(cs_pin);

  // Allow sensor power-up
  TMAG5170_Hal_DelayMs(1);

  // Return to configuration mode (in case of a warm restart).
  // Waking up from deep-sleep can take up to 500us.
  TMAG5170_WriteRegister(
    cs_pin,
    DEVICE_CONFIG::ADDRESS,
    TMAG5170_FieldSet(DEVICE_CONFIG::OPERATING_MODE, TMAG5170_Operating_Mode::CONFIGURATION)
  );
  TMAG5170_Hal_DelayUs(500);

  // Check that the sensor responds, and that the fitted device matches the configured version (A1 or A2)
  status = TMAG5170_ReadRegister(cs_pin, TEST_CONFIG::ADDRESS, &reg, TMAG5170_CMD_NONE);
  if (status != TMAG5170_Status::OK) {
    return status;
  }
  if (TMAG5170_FieldGet(TEST_CONFIG::VER, reg) != (uint16_t)Revision::VERSION) {
    return TMAG5170_Status::WRONG_REVISION;
  }

  // Sensor configuration (SENSOR_CONFIG register):
  const uint16_t sensor_config = TMAG5170_FieldSet(SENSOR_CONFIG::ANGLE_EN, sensor->angle_calculations) |
                                 TMAG5170_FieldSet(SENSOR_CONFIG::SLEEPTIME, sensor->sleep_time) |
                                 TMAG5170_FieldSet(SENSOR_CONFIG::MAG_CH_EN, sensor->magnetic_channels) |
                                 TMAG5170_FieldSet(SENSOR_CONFIG::Z_RANGE, sensor->z_range) |
                                 TMAG5170_FieldSet(SENSOR_CONFIG::Y_RANGE, sensor->y_range) |
                                 TMAG5170_FieldSet(SENSOR_CONFIG::X_RANGE, sensor->x_range);

  status = TMAG5170_WriteVerifyRegister(cs_pin, SENSOR_CONFIG::ADDRESS, sensor_config);
  if (status != TMAG5170_Status::OK) {
    return status;
  }

  // System configuration (SYSTEM_CONFIG register):
  const uint16_t system_config = TMAG5170_FieldSet(SYSTEM_CONFIG::TRIGGER_MODE, sensor->trigger_mode);
  status                       = TMAG5170_WriteVerifyRegister(cs_pin, SYSTEM_CONFIG::ADDRESS, system_config);
  if (status != TMAG5170_Status::OK) {
    return status;
  }

  // Alert configuration (ALERT_CONFIG register):
  status = TMAG5170_WriteVerifyRegister(cs_pin, ALERT_CONFIG::ADDRESS, 0x0000);
  if (status != TMAG5170_Status::OK) {
    return status;
  }

  // Device configuration (DEVICE_CONFIG register):
  const uint16_t device_config = TMAG5170_FieldSet(DEVICE_CONFIG::CONV_AVG, sensor->conversion_averaging) |
                                 TMAG5170_FieldSet(DEVICE_CONFIG::MAG_TEMPCO, sensor->temperature_coefficient) |
                                 TMAG5170_FieldSet(DEVICE_CONFIG::OPERATING_MODE, sensor->operating_mode) |
                                 TMAG5170_FieldSet(DEVICE_CONFIG::T_CH_EN, sensor->temperature_channel) |
                                 TMAG5170_FieldSet(DEVICE_CONFIG::T_RATE, sensor->temperature_conversion_rate);
  TMAG5170_WriteRegister(cs_pin, DEVICE_CONFIG::ADDRESS, device_config);

  // In SPI trigger mode, each readout triggers the next conversion.
  // Without an initial trigger, the first sensor read would come back without sensible values.
  if (TMAG5170_conversion_triggered_by_SPI(sensor->operating_mode, sensor->trigger_mode)) {
    status = TMAG5170_ReadRegister(cs_pin, SYS_STATUS::ADDRESS, &reg, TMAG5170_CMD_TRIGGER_CONVERSION);
    if (status != TMAG5170_Status::OK) {
      return status;
    }
    TMAG5170_Hal_DelayMs(5);
  }

  return TMAG5170_Status::OK;
}

template <typename Revision>
TMAG5170_Status TMAG5170_GetMagField_mT(const TMAG5170_Sensor<Revision> *sensor, double *bx, double *by, double *bz) {
  TMAG5170_Status status;
  uint16_t        raw_x, raw_y, raw_z;

  // In active trigger mode, the last read triggers the next conversion,
  // which then runs during the remainder of the sample period
  const uint8_t final_cmd = TMAG5170_conversion_triggered_by_SPI(sensor->operating_mode, sensor->trigger_mode)
                              ? TMAG5170_CMD_TRIGGER_CONVERSION
                              : TMAG5170_CMD_NONE;

  // Read conversion results
  status = TMAG5170_ReadRegister(sensor->cs_pin, X_CH_RESULT::ADDRESS, &raw_x, TMAG5170_CMD_NONE);
  if (status != TMAG5170_Status::OK) {
    return status;
  }
  status = TMAG5170_ReadRegister(sensor->cs_pin, Y_CH_RESULT::ADDRESS, &raw_y, TMAG5170_CMD_NONE);
  if (status != TMAG5170_Status::OK) {
    return status;
  }
  status = TMAG5170_ReadRegister(sensor->cs_pin, Z_CH_RESULT::ADDRESS, &raw_z, final_cmd);
  if (status != TMAG5170_Status::OK) {
    return status;
  }

  // Convert to [mT] units
  *bx = TMAG5170_Code_mT(raw_x, sensor->x_range);
  *by = TMAG5170_Code_mT(raw_y, sensor->y_range);
  *bz = TMAG5170_Code_mT(raw_z, sensor->z_range);

  return TMAG5170_Status::OK;
}

template TMAG5170_Status TMAG5170_InitSensor(TMAG5170_Sensor<TMAG5170A1> *sensor, uint8_t cs_pin);
template TMAG5170_Status TMAG5170_InitSensor(TMAG5170_Sensor<TMAG5170A2> *sensor, uint8_t cs_pin);
template TMAG5170_Status
TMAG5170_GetMagField_mT(const TMAG5170_Sensor<TMAG5170A1> *sensor, double *bx, double *by, double *bz);
template TMAG5170_Status
TMAG5170_GetMagField_mT(const TMAG5170_Sensor<TMAG5170A2> *sensor, double *bx, double *by, double *bz);


/*  Start a conversion on all sensors sharing the ALERT line  */
void TMAG5170_TriggerAlert(uint8_t alert_pin) {
  TMAG5170_Hal_WritePin(alert_pin, false);
  TMAG5170_Hal_DelayUs(TMAG5170_ALERT_PULSE_US);
  TMAG5170_Hal_WritePin(alert_pin, true);
}


/*  Note: the response to a write is not checked;
    use TMAG5170_WriteVerifyRegister() to read the register back.
 */
void TMAG5170_WriteRegister(uint8_t cs_pin, uint8_t reg, uint16_t data) {
  uint8_t tx[4] = {(uint8_t)(reg & 0x7F), (uint8_t)(data >> 8), (uint8_t)(data & 0xFF), 0x00};
  uint8_t rx[4];

  TMAG5170_Transfer(cs_pin, tx, rx);
}


/*  Write a register and read it back. Returns the read's status if it fails,
 *  VERIFICATION_MISMATCH if the readback differs from `data`, else OK.
 */
TMAG5170_Status TMAG5170_WriteVerifyRegister(uint8_t cs_pin, uint8_t reg, uint16_t data) {
  TMAG5170_Status status;
  uint16_t        readback;

  TMAG5170_WriteRegister(cs_pin, reg, data);

  status = TMAG5170_ReadRegister(cs_pin, reg, &readback, TMAG5170_CMD_NONE);
  if (status != TMAG5170_Status::OK) {
    return status;
  }

  return readback == data ? TMAG5170_Status::OK : TMAG5170_Status::VERIFICATION_MISMATCH;
}


TMAG5170_Status TMAG5170_ReadRegister(uint8_t cs_pin, uint8_t reg, uint16_t *data, uint8_t cmd) {
  uint8_t tx[4] = {(uint8_t)(TMAG5170_READ_FLAG | (reg & 0x7F)), 0x00, 0x00, (uint8_t)((cmd & 0x0F) << 4)};
  uint8_t rx[4];

  const TMAG5170_Status status = TMAG5170_Transfer(cs_pin, tx, rx);
  if (status != TMAG5170_Status::OK) {
    return status;
  }

  *data = ((uint16_t)rx[1] << 8) | rx[2];

  return TMAG5170_Status::OK;
}


/*  Private functions definitions ---------------------------------------*/

/*  Transfer one 32-bit frame. Adds the CRC to the TX frame and checks the RX frame
 *  (OK, NO_RESPONSE or CRC_ERROR).
 *
 *  TX frame: [31] R/W | [30:24] address | [23:8] data | [7:4] CMD | [3:0] CRC
 *  RX frame: [31:24] status | [23:8] data | [7:4] status | [3:0] CRC
 */
static TMAG5170_Status TMAG5170_Transfer(uint8_t cs_pin, uint8_t tx[4], uint8_t rx[4]) {
  tx[3] = (tx[3] & 0xF0) | TMAG5170_CRC4(tx);

  TMAG5170_Hal_Transfer(cs_pin, tx, rx);

  return TMAG5170_CheckRxFrame(rx);
}


#endif
