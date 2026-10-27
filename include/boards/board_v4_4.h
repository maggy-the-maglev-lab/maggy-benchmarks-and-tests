/*
 * Board 4.4: pins, geometry and mapping between chip-select and sensors
 *
 * 5 x TMAG5170A2 on SPI (LPSPI4, i.e. the driver default TMAG5170_SPI_PORT).
 *
 * Arduino-independent
 */

#ifndef BOARD_V4_4_H
#define BOARD_V4_4_H

#include <stdint.h>

namespace BOARD_V4_4 {

/* Pins ----------------------------------------------------------------*/

// Number of TMAG5170 sensors
constexpr uint8_t NUM_SENSORS = 5;

// ALERT line shared by all sensors, 10k pull-up to 3.3 V.
//  The sensor ALERT outputs are open-drain and wired-AND: the Teensy must only pull the line low or
//  release it (OUTPUT_OPENDRAIN), never drive it high.
constexpr uint8_t ALERT_PIN = 29;


/* Frames --------------------------------------------------------------*/

// Board frame: x up, y left, z out of the top side.
// Sensor array frame: origin at the centre sensor (U15), +x towards U18, +y towards U16,
//   All 5 sensor footprints share this orientation.
//   This frame is the board frame rotated about z by ARRAY_ROTATION_DEG.

constexpr double ARRAY_ROTATION_DEG = 27.811;


/* Sensors -------------------------------------------------------------*/

struct Point_mm {
  double x;
  double y;
};

// Position of a sensor in the cross
enum class Sensor_Position : uint8_t {
  CENTRE    = 0x0,
  ARM_POS_X = 0x1,
  ARM_NEG_X = 0x2,
  ARM_POS_Y = 0x3,
  ARM_NEG_Y = 0x4,
};

struct Sensor {
  uint8_t         cs;     // CS line number
  uint8_t         cs_pin; // Teensy pin, 10k pull-up to 3.3 V
  const char     *ref;    // Reference designator
  Sensor_Position position;
  Point_mm        position_mm;
};

// Distance from the centre sensor to each arm sensor
constexpr double SENSOR_SPACING_MM = 8.0;

// Mapping between CS lines and sensors
// clang-format off
constexpr Sensor SENSORS[NUM_SENSORS] = {
  {1, 24, "U14", Sensor_Position::ARM_NEG_Y, {0.0,                -SENSOR_SPACING_MM}},
  {2, 25, "U15", Sensor_Position::CENTRE,    {0.0,                0.0               }},
  {3, 26, "U16", Sensor_Position::ARM_POS_Y, {0.0,                +SENSOR_SPACING_MM}},
  {4, 27, "U17", Sensor_Position::ARM_NEG_X, {-SENSOR_SPACING_MM, 0.0               }},
  {5, 28, "U18", Sensor_Position::ARM_POS_X, {+SENSOR_SPACING_MM, 0.0               }},
};
// clang-format on


/* Solenoids and permanent magnets -------------------------------------*/

// Solenoids sit on the array axes, in line with the sensor arms; permanent
// magnets sit on the array diagonals.
constexpr uint8_t NUM_SOLENOIDS = 4;
constexpr uint8_t NUM_MAGNETS   = 4;

constexpr double SOLENOID_RADIUS_MM = 20.0;
constexpr double MAGNET_RADIUS_MM   = 17.0;


// Solenoids, ordered +x, +y, -x, -y
// clang-format off
constexpr Point_mm SOLENOIDS_MM[NUM_SOLENOIDS] = {
  {+SOLENOID_RADIUS_MM, 0.0                },
  {0.0,                 +SOLENOID_RADIUS_MM},
  {-SOLENOID_RADIUS_MM, 0.0                },
  {0.0,                 -SOLENOID_RADIUS_MM},
};

constexpr double DIAGONAL = 0.70710678118654752; // cos(45 deg)

// Permanent magnets, ordered (+x,+y), (-x,+y), (-x,-y), (+x,-y)
constexpr Point_mm MAGNETS_MM[NUM_MAGNETS] = {
  {+MAGNET_RADIUS_MM * DIAGONAL, +MAGNET_RADIUS_MM * DIAGONAL},
  {-MAGNET_RADIUS_MM * DIAGONAL, +MAGNET_RADIUS_MM * DIAGONAL},
  {-MAGNET_RADIUS_MM * DIAGONAL, -MAGNET_RADIUS_MM * DIAGONAL},
  {+MAGNET_RADIUS_MM * DIAGONAL, -MAGNET_RADIUS_MM * DIAGONAL},
};
// clang-format on

} // namespace BOARD_V4_4

#endif // BOARD_V4_4_H
