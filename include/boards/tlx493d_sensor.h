/*
 * Fitted TLx493D sensor on boards 4.1-4.3
 *
 * The boards share the footprint, but are fitted with different sensors.
 * Each environment should set the fitted sensor with a build flag. Options are:
 *   -D MAG_SENSOR_TLV493D_A1B6, corresponding to TLV493D-A1B6
 *   -D MAG_SENSOR_TLx493D_A2B6, corresponding to TLI493D-A2B6
 *                                             or TLE493D-A2B6
 *
 * Arduino-independent
 */

#ifndef TLX493D_SENSOR_H
#define TLX493D_SENSOR_H

#if defined(MAG_SENSOR_TLV493D_A1B6)
#include "TLV493D.h"
#include "TLV493D_Registers.h"
#define MAG_SENSOR_NAME   "TLV493D"
#define MAG_SENSOR_DRIVER TLV493D
#elif defined(MAG_SENSOR_TLx493D_A2B6)
#include "TLx493D_A2B6.h"
#include "TLx493D_A2B6_Registers.h"
#define MAG_SENSOR_NAME   "TLx493D-A2B6"
#define MAG_SENSOR_DRIVER TLx493D_A2B6
#else
#error "Set the fitted sensor in platformio.ini"
#endif

#endif // TLX493D_SENSOR_H
