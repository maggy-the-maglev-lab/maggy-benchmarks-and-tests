/*
 * Board 4.1: pins and mapping between I2C switch channels and sensors
 *
 * 8x TLx493D on I2C, each on its own channel of a TCA9548A I2C switch.
 *   The sensors all answer at the same address, so a channel must be selected before each one is accessed.
 * 4x INA214 on analog inputs, one per solenoid.
 *
 * The fitted sensor is set with a build flag (see tlx493d_sensor.h).
 * Environments can also set `BYPASS_MUX` on a modified 4.1 which bypasses the MUX to only use the centre sensor.
 *
 * Arduino-independent
 */

#ifndef BOARD_V4_1_H
#define BOARD_V4_1_H

#include "boards/tlx493d_sensor.h"

#include <stdint.h>

namespace BOARD_V4_1 {

/* Board ---------------------------------------------------------------*/

#ifdef BYPASS_MUX
constexpr const char *NAME = "4.1-" MAG_SENSOR_NAME "-mux-bypassed";
#else
constexpr const char *NAME = "4.1-" MAG_SENSOR_NAME;
#endif

// Driver of every fitted sensor
namespace MagDriver = ::MAG_SENSOR_DRIVER;


/* Pins ----------------------------------------------------------------*/

// TCA9548A I2C switch (U7), on Wire (SDA 18, SCL 19). A2-A0 are tied to GND.
constexpr uint8_t MUX_ADDRESS = 0x70;

// RESET of the TCA9548A (I2C_RST), 1k2 pull-up to 3.3 V
constexpr uint8_t MUX_RESET_PIN = 26;


/* Sensors -------------------------------------------------------------*/

struct MagSensor {
  uint8_t     mux_channel; // TCA9548A channel, also the N of "SensorN" on the silkscreen
  const char *ref;         // Reference designator
};

#ifdef BYPASS_MUX

constexpr bool    USES_MUX        = false;
constexpr uint8_t NUM_MAG_SENSORS = 1;

// With the switch bypassed, only the centre sensor is on the bus
constexpr MagSensor SENSORS[NUM_MAG_SENSORS] = {
  {7, "U17"}, // centre
};

// Index of the centre sensor in SENSORS
constexpr uint8_t CENTRE = 0;

#else

constexpr bool    USES_MUX        = true;
constexpr uint8_t NUM_MAG_SENSORS = 8;

// Sensors, indexed by mux channel. Four sensors sit about 8 mm from the centre sensor (U17), and three about 35 mm.
constexpr MagSensor SENSORS[NUM_MAG_SENSORS] = {
  {0, "U10"}, // 8 mm
  {1, "U11"}, // 8 mm
  {2, "U12"}, // 35 mm
  {3, "U13"}, // 35 mm
  {4, "U14"}, // 35 mm
  {5, "U15"}, // 8 mm
  {6, "U16"}, // 8 mm
  {7, "U17"}, // centre
};

// Index of the centre sensor in SENSORS
constexpr uint8_t CENTRE = 7;

#endif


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

} // namespace BOARD_V4_1

#endif // BOARD_V4_1_H
