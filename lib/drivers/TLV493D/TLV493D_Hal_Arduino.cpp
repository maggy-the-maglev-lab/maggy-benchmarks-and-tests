/*
 * TLV493D hardware abstraction layer for Teensy/Arduino.
 */

#ifndef MATLAB_MEX_FILE

/* Includes ------------------------------------------------------------*/
#include "TLV493D.h"
#include "TLV493D_Hal.h"

#include <Arduino.h>
#include <Wire.h>


/* Functions definitions -----------------------------------------------*/

namespace TLV493D_HAL {

void init_i2c(void) {
  TLV493D_I2C_PORT.begin();
  TLV493D_I2C_PORT.setClock(TLV493D::I2C_CLOCK_HZ);
}


bool write(uint8_t address, const uint8_t *data, uint8_t length) {
  TLV493D_I2C_PORT.beginTransmission(address);
  TLV493D_I2C_PORT.write(data, length);
  return TLV493D_I2C_PORT.endTransmission() == 0;
}


bool read(uint8_t address, uint8_t *data, uint8_t length) {
  if (TLV493D_I2C_PORT.requestFrom(address, length) != length) {
    return false;
  }
  for (uint8_t i = 0; i < length; ++i) {
    data[i] = (uint8_t)TLV493D_I2C_PORT.read();
  }
  return true;
}


void delay_ms(uint32_t ms) { delay(ms); }

} // namespace TLV493D_HAL

#endif
