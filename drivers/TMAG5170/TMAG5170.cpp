/*
 * TMAG5170 3D linear Hall-effect sensor driver (SPI) for Teensy/Arduino.
 *
 * Ported from the Zephyr RTOS TMAG5170 driver:
 *   https://github.com/zephyrproject-rtos/zephyr/tree/main/drivers/sensor/ti/tmag5170
 *   Copyright (c) 2023 Michal Morsisko
 *   SPDX-License-Identifier: Apache-2.0
 */

#ifndef MATLAB_MEX_FILE

/*  Includes ------------------------------------------------------------*/
#include <Arduino.h>
#include <SPI.h>
#include "TMAG5170.h"

/*  Defines -------------------------------------------------------------*/

/*  Register map
 *  Fields are listed from MSB to LSB as in the
 *  datasheet register tables (section 7.6.1).
 */
struct bitfield {
  uint8_t msb;
  uint8_t lsb;
};

// clang-format off

namespace DEVICE_CONFIG {
constexpr uint8_t  ADDRESS        = 0x00;
//                 RESERVED       = {15, 15};
constexpr bitfield CONV_AVG       = {14, 12};
//                 RESERVED       = {11, 10};
constexpr bitfield MAG_TEMPCO     = {9, 8};
//                 RESERVED       = { 7,  7};
constexpr bitfield OPERATING_MODE = {6, 4};
constexpr bitfield T_CH_EN        = {3, 3};
constexpr bitfield T_RATE         = {2, 2};
constexpr bitfield T_HLT_EN       = {1, 1};
//                 RESERVED       = { 0,  0};
} // namespace DEVICE_CONFIG

namespace SENSOR_CONFIG {
constexpr uint8_t  ADDRESS   = 0x01;
constexpr bitfield ANGLE_EN  = {15, 14};
constexpr bitfield SLEEPTIME = {13, 10};
constexpr bitfield MAG_CH_EN = {9, 6};
constexpr bitfield Z_RANGE   = {5, 4};
constexpr bitfield Y_RANGE   = {3, 2};
constexpr bitfield X_RANGE   = {1, 0};
} // namespace SENSOR_CONFIG

namespace SYSTEM_CONFIG {
constexpr uint8_t  ADDRESS      = 0x02;
//                 RESERVED     = {15, 14};
constexpr bitfield DIAG_SEL     = {13, 12};
//                 RESERVED     = {11, 11};
constexpr bitfield TRIGGER_MODE = {10, 9};
constexpr bitfield DATA_TYPE    = {8, 6};
constexpr bitfield DIAG_EN      = {5, 5};
//                 RESERVED     = { 4,  3};
constexpr bitfield Z_HLT_EN     = {2, 2};
constexpr bitfield Y_HLT_EN     = {1, 1};
constexpr bitfield X_HLT_EN     = {0, 0};
} // namespace SYSTEM_CONFIG

namespace ALERT_CONFIG {
constexpr uint8_t  ADDRESS     = 0x03;
//                 RESERVED    = {15, 14};
constexpr bitfield ALERT_LATCH = {13, 13};
constexpr bitfield ALERT_MODE  = {12, 12};
constexpr bitfield STATUS_ALRT = {11, 11};
//                 RESERVED    = {10,  9};
constexpr bitfield RSLT_ALRT   = {8, 8};
//                 RESERVED    = { 7,  6};
constexpr bitfield THRX_COUNT  = {5, 4};
constexpr bitfield T_THRX_ALRT = {3, 3};
constexpr bitfield Z_THRX_ALRT = {2, 2};
constexpr bitfield Y_THRX_ALRT = {1, 1};
constexpr bitfield X_THRX_ALRT = {0, 0};
} // namespace ALERT_CONFIG

namespace X_THRX_CONFIG {
constexpr uint8_t  ADDRESS        = 0x04;
constexpr bitfield X_HI_THRESHOLD = {15, 8};
constexpr bitfield X_LO_THRESHOLD = {7, 0};
} // namespace X_THRX_CONFIG

namespace Y_THRX_CONFIG {
constexpr uint8_t  ADDRESS        = 0x05;
constexpr bitfield Y_HI_THRESHOLD = {15, 8};
constexpr bitfield Y_LO_THRESHOLD = {7, 0};
} // namespace Y_THRX_CONFIG

namespace Z_THRX_CONFIG {
constexpr uint8_t  ADDRESS        = 0x06;
constexpr bitfield Z_HI_THRESHOLD = {15, 8};
constexpr bitfield Z_LO_THRESHOLD = {7, 0};
} // namespace Z_THRX_CONFIG

namespace T_THRX_CONFIG {
constexpr uint8_t  ADDRESS        = 0x07;
constexpr bitfield T_HI_THRESHOLD = {15, 8};
constexpr bitfield T_LO_THRESHOLD = {7, 0};
} // namespace T_THRX_CONFIG

namespace CONV_STATUS {
constexpr uint8_t  ADDRESS     = 0x08;
//                 RESERVED    = {15, 14};
constexpr bitfield RDY         = {13, 13};
constexpr bitfield A           = {12, 12};
constexpr bitfield T           = {11, 11};
constexpr bitfield Z           = {10, 10};
constexpr bitfield Y           = {9, 9};
constexpr bitfield X           = {8, 8};
//                 RESERVED    = { 7,  7};
constexpr bitfield SET_COUNT   = {6, 4};
//                 RESERVED    = { 3,  2};
constexpr bitfield ALRT_STATUS = {1, 0};
} // namespace CONV_STATUS

namespace X_CH_RESULT {
constexpr uint8_t  ADDRESS     = 0x09;
constexpr bitfield X_CH_RESULT = {15, 0};
} // namespace X_CH_RESULT

namespace Y_CH_RESULT {
constexpr uint8_t  ADDRESS     = 0x0A;
constexpr bitfield Y_CH_RESULT = {15, 0};
} // namespace Y_CH_RESULT

namespace Z_CH_RESULT {
constexpr uint8_t  ADDRESS     = 0x0B;
constexpr bitfield Z_CH_RESULT = {15, 0};
} // namespace Z_CH_RESULT

namespace TEMP_RESULT {
constexpr uint8_t  ADDRESS     = 0x0C;
constexpr bitfield TEMP_RESULT = {15, 0};
} // namespace TEMP_RESULT

namespace AFE_STATUS {
constexpr uint8_t  ADDRESS   = 0x0D;
constexpr bitfield CFG_RESET = {15, 15};
//                 RESERVED  = {14, 13};
constexpr bitfield SENS_STAT = {12, 12};
constexpr bitfield TEMP_STAT = {11, 11};
constexpr bitfield ZHS_STAT  = {10, 10};
constexpr bitfield YHS_STAT  = {9, 9};
constexpr bitfield XHS_STAT  = {8, 8};
//                 RESERVED  = { 7,  2};
constexpr bitfield TRIM_STAT = {1, 1};
constexpr bitfield LDO_STAT  = {0, 0};
} // namespace AFE_STATUS

namespace SYS_STATUS {
constexpr uint8_t  ADDRESS        = 0x0E;
constexpr bitfield ALRT_LVL       = {15, 15};
constexpr bitfield ALRT_DRV       = {14, 14};
constexpr bitfield SDO_DRV        = {13, 13};
constexpr bitfield CRC_STAT       = {12, 12};
constexpr bitfield FRAME_STAT     = {11, 11};
constexpr bitfield OPERATING_STAT = {10, 8};
//                 RESERVED       = { 7,  6};
constexpr bitfield VCC_OV         = {5, 5};
constexpr bitfield VCC_UV         = {4, 4};
constexpr bitfield TEMP_THX       = {3, 3};
constexpr bitfield ZCH_THX        = {2, 2};
constexpr bitfield YCH_THX        = {1, 1};
constexpr bitfield XCH_THX        = {0, 0};
} // namespace SYS_STATUS

namespace TEST_CONFIG {
constexpr uint8_t  ADDRESS     = 0x0F;
//                 RESERVED    = {15,  6};
constexpr bitfield VER         = {5, 4};
//                 RESERVED    = { 3,  3};
constexpr bitfield CRC_DIS     = {2, 2};
constexpr bitfield OSC_CNT_CTL = {1, 0};
} // namespace TEST_CONFIG

namespace OSC_MONITOR {
constexpr uint8_t  ADDRESS   = 0x10;
constexpr bitfield OSC_COUNT = {15, 0};
} // namespace OSC_MONITOR

namespace MAG_GAIN_CONFIG {
constexpr uint8_t  ADDRESS        = 0x11;
constexpr bitfield GAIN_SELECTION = {15, 14};
//                 RESERVED       = {13, 11};
constexpr bitfield GAIN_VALUE     = {10, 0};
} // namespace MAG_GAIN_CONFIG

namespace MAG_OFFSET_CONFIG {
constexpr uint8_t  ADDRESS          = 0x12;
constexpr bitfield OFFSET_SELECTION = {15, 14};
constexpr bitfield OFFSET_VALUE1    = {13, 7};
constexpr bitfield OFFSET_VALUE2    = {6, 0};
} // namespace MAG_OFFSET_CONFIG

namespace ANGLE_RESULT {
constexpr uint8_t  ADDRESS      = 0x13;
constexpr bitfield ANGLE_RESULT = {15, 0};
} // namespace ANGLE_RESULT

namespace MAGNITUDE_RESULT {
constexpr uint8_t  ADDRESS          = 0x14;
constexpr bitfield MAGNITUDE_RESULT = {15, 0};
} // namespace MAGNITUDE_RESULT

// clang-format on

/*  Command bits (frame bits 7:4): CMD0 triggers a conversion at CS rising edge  */
#define TMAG5170_CMD_NONE               0x0U
#define TMAG5170_CMD_TRIGGER_CONVERSION 0x1U

/*  Read flag (frame bit 31)  */
#define TMAG5170_READ_FLAG 0x80U

/*  CRC-4 (polynomial x^4 + x + 1, seed 0xF)  */
#define TMAG5170_CRC_SEED 0x0FU
#define TMAG5170_CRC_POLY 0x03U


/*  Private functions prototypes ----------------------------------------*/
static bool    TMAG5170_Transfer(uint8_t cs_pin, uint8_t tx[4], uint8_t rx[4]);
static void    TMAG5170_WriteRegister(uint8_t cs_pin, uint8_t reg, uint16_t data);
static bool    TMAG5170_WriteVerifyRegister(uint8_t cs_pin, uint8_t reg, uint16_t data);
static bool    TMAG5170_ReadRegister(uint8_t cs_pin, uint8_t reg, uint16_t *data, uint8_t cmd);
static uint8_t TMAG5170_CRC4(const uint8_t frame[4]);

static constexpr uint16_t TMAG5170_FieldMask(bitfield field) {
  return (uint16_t)(((1UL << (field.msb - field.lsb + 1)) - 1UL) << field.lsb);
}

template <typename T> static constexpr uint16_t TMAG5170_FieldSet(bitfield field, T value) {
  return (uint16_t)(((uint16_t)value << field.lsb) & TMAG5170_FieldMask(field));
}

static constexpr uint16_t TMAG5170_FieldGet(bitfield field, uint16_t reg) {
  return (uint16_t)((reg & TMAG5170_FieldMask(field)) >> field.lsb);
}


/*  Full-scale magnetic range [mT] of an X/Y/Z_RANGE setting  */
static constexpr double TMAG5170_FullScale_mT(TMAG5170A1::Range range) {
  switch (range) {
  case TMAG5170A1::Range::PM_25mT:
    return 25.0;
  case TMAG5170A1::Range::PM_100mT:
    return 100.0;
  default:
    return 50.0;
  }
}

static constexpr double TMAG5170_FullScale_mT(TMAG5170A2::Range range) {
  switch (range) {
  case TMAG5170A2::Range::PM_75mT:
    return 75.0;
  case TMAG5170A2::Range::PM_300mT:
    return 300.0;
  default:
    return 150.0;
  }
}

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
template <typename Revision> bool TMAG5170_InitSensor(TMAG5170_Sensor<Revision> *sensor, uint8_t cs_pin) {
  uint16_t reg;

  // Initialize chip-select line and SPI port
  sensor->cs_pin = cs_pin;
  pinMode(cs_pin, OUTPUT);
  digitalWrite(cs_pin, HIGH);
  TMAG5170_SPI_PORT.begin();

  // Allow sensor power-up
  delay(1);

  // Return to configuration mode (in case of a warm restart).
  // Waking up from deep-sleep can take up to 500us.
  TMAG5170_WriteRegister(
    cs_pin,
    DEVICE_CONFIG::ADDRESS,
    TMAG5170_FieldSet(DEVICE_CONFIG::OPERATING_MODE, TMAG5170_Operating_Mode::CONFIGURATION)
  );
  delayMicroseconds(500);

  // Check that the fitted device matches the configured version (A1 or A2)
  // (also checks that the sensor responds)
  if (!TMAG5170_ReadRegister(cs_pin, TEST_CONFIG::ADDRESS, &reg, TMAG5170_CMD_NONE) ||
      TMAG5170_FieldGet(TEST_CONFIG::VER, reg) != (uint16_t)Revision::VERSION) {
    return false;
  }

  // Sensor configuration (SENSOR_CONFIG register):
  const uint16_t sensor_config = TMAG5170_FieldSet(SENSOR_CONFIG::ANGLE_EN, sensor->angle_calculations) |
                                 TMAG5170_FieldSet(SENSOR_CONFIG::SLEEPTIME, sensor->sleep_time) |
                                 TMAG5170_FieldSet(SENSOR_CONFIG::MAG_CH_EN, sensor->magnetic_channels) |
                                 TMAG5170_FieldSet(SENSOR_CONFIG::Z_RANGE, sensor->z_range) |
                                 TMAG5170_FieldSet(SENSOR_CONFIG::Y_RANGE, sensor->y_range) |
                                 TMAG5170_FieldSet(SENSOR_CONFIG::X_RANGE, sensor->x_range);

  if (!TMAG5170_WriteVerifyRegister(cs_pin, SENSOR_CONFIG::ADDRESS, sensor_config)) {
    return false;
  }

  // System configuration (SYSTEM_CONFIG register):
  const uint16_t system_config = TMAG5170_FieldSet(SYSTEM_CONFIG::TRIGGER_MODE, sensor->trigger_mode);
  if (!TMAG5170_WriteVerifyRegister(cs_pin, SYSTEM_CONFIG::ADDRESS, system_config)) {
    return false;
  }

  // Alert configuration (ALERT_CONFIG register):
  if (!TMAG5170_WriteVerifyRegister(cs_pin, ALERT_CONFIG::ADDRESS, 0x0000)) {
    return false;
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
    if (!TMAG5170_ReadRegister(cs_pin, SYS_STATUS::ADDRESS, &reg, TMAG5170_CMD_TRIGGER_CONVERSION)) {
      return false;
    }
    delay(5);
  }

  return true;
}

template <typename Revision>
bool TMAG5170_GetMagField_mT(const TMAG5170_Sensor<Revision> *sensor, double *bx, double *by, double *bz) {
  uint16_t raw_x, raw_y, raw_z;

  // In active trigger mode, the last read triggers the next conversion,
  // which then runs during the remainder of the sample period
  const uint8_t final_cmd = TMAG5170_conversion_triggered_by_SPI(sensor->operating_mode, sensor->trigger_mode)
                              ? TMAG5170_CMD_TRIGGER_CONVERSION
                              : TMAG5170_CMD_NONE;

  // Read conversion results
  if (!TMAG5170_ReadRegister(sensor->cs_pin, X_CH_RESULT::ADDRESS, &raw_x, TMAG5170_CMD_NONE) ||
      !TMAG5170_ReadRegister(sensor->cs_pin, Y_CH_RESULT::ADDRESS, &raw_y, TMAG5170_CMD_NONE) ||
      !TMAG5170_ReadRegister(sensor->cs_pin, Z_CH_RESULT::ADDRESS, &raw_z, final_cmd)) {
    return false;
  }

  // Convert to [mT] units.
  // Results are 16-bit two's complement over the full range: B = code * range / 2^15
  *bx = ((double)(int16_t)raw_x) * TMAG5170_FullScale_mT(sensor->x_range) / 32768.0;
  *by = ((double)(int16_t)raw_y) * TMAG5170_FullScale_mT(sensor->y_range) / 32768.0;
  *bz = ((double)(int16_t)raw_z) * TMAG5170_FullScale_mT(sensor->z_range) / 32768.0;

  return true;
}

template bool TMAG5170_InitSensor(TMAG5170_Sensor<TMAG5170A1> *sensor, uint8_t cs_pin);
template bool TMAG5170_InitSensor(TMAG5170_Sensor<TMAG5170A2> *sensor, uint8_t cs_pin);
template bool TMAG5170_GetMagField_mT(const TMAG5170_Sensor<TMAG5170A1> *sensor, double *bx, double *by, double *bz);
template bool TMAG5170_GetMagField_mT(const TMAG5170_Sensor<TMAG5170A2> *sensor, double *bx, double *by, double *bz);


/*  Start a conversion on all sensors sharing the ALERT line  */
void TMAG5170_TriggerAlert(uint8_t alert_pin) {
  digitalWrite(alert_pin, LOW);
  delayMicroseconds(TMAG5170_ALERT_PULSE_US);
  digitalWrite(alert_pin, HIGH);
}


/*  Private functions definitions ---------------------------------------*/

/*  Transfer one 32-bit frame. Adds the CRC to the TX frame and returns
 *  false if the CRC of the RX frame is invalid.
 *
 *  TX frame: [31] R/W | [30:24] address | [23:8] data | [7:4] CMD | [3:0] CRC
 *  RX frame: [31:24] status | [23:8] data | [7:4] status | [3:0] CRC
 */
static bool TMAG5170_Transfer(uint8_t cs_pin, uint8_t tx[4], uint8_t rx[4]) {
  tx[3] = (tx[3] & 0xF0) | TMAG5170_CRC4(tx);

  TMAG5170_SPI_PORT.beginTransaction(SPISettings(TMAG5170_SPI_CLOCK_HZ, MSBFIRST, SPI_MODE0));
  digitalWrite(cs_pin, LOW);
  for (uint8_t i = 0; i < 4; ++i) {
    rx[i] = TMAG5170_SPI_PORT.transfer(tx[i]);
  }
  digitalWrite(cs_pin, HIGH);
  TMAG5170_SPI_PORT.endTransaction();

  return (rx[3] & 0x0F) == TMAG5170_CRC4(rx);
}


/*  Note: the response to a write is not checked;
    use TMAG5170_WriteVerifyRegister() to read the register back.
 */
static void TMAG5170_WriteRegister(uint8_t cs_pin, uint8_t reg, uint16_t data) {
  uint8_t tx[4] = {(uint8_t)(reg & 0x7F), (uint8_t)(data >> 8), (uint8_t)(data & 0xFF), 0x00};
  uint8_t rx[4];

  TMAG5170_Transfer(cs_pin, tx, rx);
}


static bool TMAG5170_WriteVerifyRegister(uint8_t cs_pin, uint8_t reg, uint16_t data) {
  uint16_t readback;

  TMAG5170_WriteRegister(cs_pin, reg, data);

  return TMAG5170_ReadRegister(cs_pin, reg, &readback, TMAG5170_CMD_NONE) && readback == data;
}


static bool TMAG5170_ReadRegister(uint8_t cs_pin, uint8_t reg, uint16_t *data, uint8_t cmd) {
  uint8_t tx[4] = {(uint8_t)(TMAG5170_READ_FLAG | (reg & 0x7F)), 0x00, 0x00, (uint8_t)((cmd & 0x0F) << 4)};
  uint8_t rx[4];

  if (!TMAG5170_Transfer(cs_pin, tx, rx)) {
    return false;
  }

  *data = ((uint16_t)rx[1] << 8) | rx[2];

  return true;
}


/*  CRC-4 over the 32-bit frame with its CRC field (bits 3:0) set to zero.
 *  Check value: the frame 0x0F000400 has CRC 0x7.
 */
static uint8_t TMAG5170_CRC4(const uint8_t frame[4]) {
  uint32_t word = ((uint32_t)frame[0] << 24) | //
                  ((uint32_t)frame[1] << 16) | //
                  ((uint32_t)frame[2] << 8) |  //
                  ((uint32_t)(frame[3] & 0xF0));
  uint8_t crc = TMAG5170_CRC_SEED;

  for (int8_t i = 31; i >= 0; --i) {
    uint8_t inv = ((word >> i) & 0x01) ^ ((crc >> 3) & 0x01);
    crc         = ((crc << 1) & 0x0F) ^ (inv ? TMAG5170_CRC_POLY : 0x00);
  }

  return crc;
}


#endif
