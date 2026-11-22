/*
 * TCA9548A 8-channel I2C switch driver for Teensy/Arduino.
 *
 * Author: Theodor Johansson (tajohans@ntnu.no)
 */

#ifndef MATLAB_MEX_FILE

/*  Includes ------------------------------------------------------------*/
#include "TCA9548A.h"

#include <Arduino.h>
#include <Wire.h>

namespace TCA9548A {

/*  Private functions prototypes ----------------------------------------*/
static bool write_control(const Mux *mux, uint8_t control);


/*  Functions definitions -----------------------------------------------*/

bool init_mux(Mux *mux, uint8_t address, uint8_t reset_pin) {
  mux->address   = address;
  mux->reset_pin = reset_pin;

  TCA9548A_I2C_PORT.begin();
  TCA9548A_I2C_PORT.setClock(I2C_CLOCK_HZ);

  pinMode(reset_pin, OUTPUT);
  digitalWrite(reset_pin, HIGH);
  reset(mux);

  const bool mux_talks = disable_all(mux);
  return mux_talks;
}


bool select_channel(const Mux *mux, uint8_t channel) {
  if (channel >= NUM_CHANNELS) {
    return false;
  }

  const bool written = write_control(mux, channel_mask(channel));
  return written;
}


bool disable_all(const Mux *mux) { return write_control(mux, 0x00); }


void reset(const Mux *mux) {
  digitalWrite(mux->reset_pin, LOW);
  delayMicroseconds(RESET_PULSE_US);
  digitalWrite(mux->reset_pin, HIGH);
}


/*  Private functions definitions ---------------------------------------*/

static bool write_control(const Mux *mux, uint8_t control) {
  TCA9548A_I2C_PORT.beginTransmission(mux->address);
  TCA9548A_I2C_PORT.write(control);
  return TCA9548A_I2C_PORT.endTransmission() == 0;
}

} // namespace TCA9548A

#endif
