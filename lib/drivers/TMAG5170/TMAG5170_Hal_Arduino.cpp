/*
 * TMAG5170 hardware abstraction layer for Teensy/Arduino.
 */

#ifndef MATLAB_MEX_FILE

/* Includes ------------------------------------------------------------*/
#include <Arduino.h>
#include <SPI.h>
#include "TMAG5170.h"
#include "TMAG5170_Hal.h"


/* Functions definitions -----------------------------------------------*/

void TMAG5170_Hal_InitSpi(uint8_t cs_pin) {
  pinMode(cs_pin, OUTPUT);
  digitalWrite(cs_pin, HIGH);
  TMAG5170_SPI_PORT.begin();
}


void TMAG5170_Hal_Transfer(uint8_t cs_pin, const uint8_t tx[4], uint8_t rx[4]) {
  TMAG5170_SPI_PORT.beginTransaction(SPISettings(TMAG5170_SPI_CLOCK_HZ, MSBFIRST, SPI_MODE0));
  digitalWrite(cs_pin, LOW);
  for (uint8_t i = 0; i < 4; ++i) {
    rx[i] = TMAG5170_SPI_PORT.transfer(tx[i]);
  }
  digitalWrite(cs_pin, HIGH);
  TMAG5170_SPI_PORT.endTransaction();
}


void TMAG5170_Hal_WritePin(uint8_t pin, bool high) { digitalWrite(pin, high ? HIGH : LOW); }


void TMAG5170_Hal_DelayMs(uint32_t ms) { delay(ms); }


void TMAG5170_Hal_DelayUs(uint32_t us) { delayMicroseconds(us); }


#endif
