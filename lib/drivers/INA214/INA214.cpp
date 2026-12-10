/*
 * INA214 current-shunt monitor driver for Teensy/Arduino.
 *
 * Author: Theodor Johansson (tajohans@ntnu.no)
 */

#ifndef MATLAB_MEX_FILE

/*  Includes ------------------------------------------------------------*/
#include "INA214.h"

#include <Arduino.h>

namespace INA214 {

/*  Functions definitions -----------------------------------------------*/

void init_sensor(Sensor *sensor, uint8_t pin) {
  sensor->pin = pin;

  // The INA214 drives the pin, so it gets no pull resistor or keeper
  pinMode(pin, INPUT_DISABLE);

  analogReadResolution(ADC_RESOLUTION_BITS);
  analogReadAveraging(ADC_AVERAGING);
}


double get_current_A(const Sensor *sensor) { return code_A((uint16_t)analogRead(sensor->pin), *sensor); }

} // namespace INA214

#endif
