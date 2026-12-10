/*
 * Board 4.2: pins and sensors
 *
 * 1x TLx493D on I2C, in the centre.
 * 4x INA214 on analog inputs, one per solenoid.
 *
 * The fitted sensor is set with a build flag (see tlx493d_sensor.h).
 *
 * Arduino-independent
 */

#ifndef BOARD_V4_2_H
#define BOARD_V4_2_H

#include "boards/tlx493d_sensor.h"

#include <stdint.h>

#ifdef BYPASS_MUX
#error "BYPASS_MUX is only for board 4.1, board 4.2 has no I2C switch"
#endif

namespace BOARD_V4_2 {

/* Board ---------------------------------------------------------------*/

constexpr const char *NAME = "4.2-" MAG_SENSOR_NAME;

// Driver of the fitted sensor
namespace MagDriver = ::MAG_SENSOR_DRIVER;


/* Pins ----------------------------------------------------------------*/

// The sensor is on Wire (SDA 18, SCL 19), the default I2C port of both drivers


/* Sensors -------------------------------------------------------------*/

constexpr bool    USES_MUX        = false;
constexpr uint8_t NUM_MAG_SENSORS = 1;

struct MagSensor {
  const char *ref; // Reference designator
};

constexpr MagSensor SENSORS[NUM_MAG_SENSORS] = {
  {"U17"}, // centre
};

// Index of the centre sensor in SENSORS
constexpr uint8_t CENTRE = 0;


/* Current sensors -----------------------------------------------------*/

constexpr uint8_t NUM_SOLENOIDS = 4;

constexpr double CURRENT_SHUNT_OHM   = 0.015;
constexpr double CURRENT_REFERENCE_V = 1.65;

struct CurrentSensor {
  uint8_t     cur_index; // CUR_SOL line number in the schematic
  uint8_t     pin;       // Teensy pin
  const char *ref;       // Reference designator
};

// Current sensors, ordered as the solenoids they measure, as marked on the silkscreen
constexpr CurrentSensor CURRENT_SENSORS[NUM_SOLENOIDS] = {
  {2, 22, "U31"}, // +X
  {3, 20, "U33"}, // +Y
  {4, 21, "U32"}, // -X
  {1, 23, "U30"}, // -Y
};

} // namespace BOARD_V4_2

#endif // BOARD_V4_2_H
