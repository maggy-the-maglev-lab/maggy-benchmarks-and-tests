/*
 * TLx493D-A2B6 hardware abstraction layer for Teensy/Arduino.
 */

#ifndef MATLAB_MEX_FILE

/* Includes ------------------------------------------------------------*/
#include "TLx493D_A2B6.h"
#include "TLx493D_A2B6_Hal.h"

#include <Arduino.h>
#include <Wire.h>


/* Functions definitions -----------------------------------------------*/

namespace TLX493D_A2B6_HAL {

void init_i2c(void) {
  TLX493D_A2B6_I2C_PORT.begin();
  TLX493D_A2B6_I2C_PORT.setClock(TLx493D_A2B6::I2C_CLOCK_HZ);
}


bool write(uint8_t address, const uint8_t *data, uint8_t length) {
  TLX493D_A2B6_I2C_PORT.beginTransmission(address);
  TLX493D_A2B6_I2C_PORT.write(data, length);
  return TLX493D_A2B6_I2C_PORT.endTransmission() == 0;
}


bool read(uint8_t address, uint8_t *data, uint8_t length) {
  if (TLX493D_A2B6_I2C_PORT.requestFrom(address, length) != length) {
    return false;
  }
  for (uint8_t i = 0; i < length; ++i) {
    data[i] = (uint8_t)TLX493D_A2B6_I2C_PORT.read();
  }
  return true;
}


void delay_ms(uint32_t ms) { delay(ms); }

} // namespace TLX493D_A2B6_HAL

#endif
