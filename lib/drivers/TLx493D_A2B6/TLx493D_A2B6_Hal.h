/*
 * TLx493D-A2B6 hardware abstraction layer.
 */

#ifndef TLX493D_A2B6_HAL_H
#define TLX493D_A2B6_HAL_H

#include <stdint.h>

namespace TLX493D_A2B6_HAL {

// Start the I2C port
void init_i2c(void);

// Write `length` bytes to the device at `address`. Returns false if the device does not acknowledge.
bool write(uint8_t address, const uint8_t *data, uint8_t length);

// Read `length` bytes from the device at `address`. Returns false if fewer bytes arrive.
bool read(uint8_t address, uint8_t *data, uint8_t length);

// Blocking delay
void delay_ms(uint32_t ms);

} // namespace TLX493D_A2B6_HAL


#endif // TLX493D_A2B6_HAL_H
