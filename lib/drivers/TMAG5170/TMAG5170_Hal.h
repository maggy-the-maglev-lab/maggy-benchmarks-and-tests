/*
 * TMAG5170 hardware abstraction layer.
 */

#ifndef TMAG5170_HAL_H
#define TMAG5170_HAL_H

#include <stdint.h>

// Configure the chip-select line (deasserted) and start the SPI port
void TMAG5170_Hal_InitSpi(uint8_t cs_pin);

// Transfer one 32-bit frame (MSB first, SPI mode 0) with the chip-select line asserted
void TMAG5170_Hal_Transfer(uint8_t cs_pin, const uint8_t tx[4], uint8_t rx[4]);

// Set a digital output pin high or low
void TMAG5170_Hal_WritePin(uint8_t pin, bool high);

// Blocking delays
void TMAG5170_Hal_DelayMs(uint32_t ms);
void TMAG5170_Hal_DelayUs(uint32_t us);

#endif // TMAG5170_HAL_H
