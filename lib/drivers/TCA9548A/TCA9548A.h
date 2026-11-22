/*
 * TCA9548A 8-channel I2C switch driver for Teensy/Arduino.
 *
 * The switch connects the main I2C bus to any of its 8 downstream channels.
 *
 * Author: Theodor Johansson (tajohans@ntnu.no)
 */

#ifndef TCA9548A_H
#define TCA9548A_H

#include <stdint.h>

namespace TCA9548A {

/*  Configuration -------------------------------------------------------*/

// I2C port and clock  */
#define TCA9548A_I2C_PORT Wire
constexpr uint32_t I2C_CLOCK_HZ = 400000;

// Number of downstream channels
constexpr uint8_t NUM_CHANNELS = 8;

// Width of the (active-low) RESET pulse [us]
constexpr uint32_t RESET_PULSE_US = 1;
static_assert(RESET_PULSE_US >= 1, "RESET_PULSE_US must be at least tW(L), 6 ns");


/*  Types ---------------------------------------------------------------*/

// Per-switch state
struct Mux {
  uint8_t address;   // 0x70 to 0x77, set by A2-A0
  uint8_t reset_pin; // Teensy pin on RESET
};


/*  Conversions ---------------------------------------------------------*/

// Control register value that connects only `channel`: bit n connects channel n
static constexpr uint8_t channel_mask(uint8_t channel) { return (uint8_t)(1U << channel); }


/*  Functions prototypes ------------------------------------------------*/

// Start the I2C port and reset the switch, which disconnects every channel.
// Returns false if the switch does not acknowledge.
bool init_mux(Mux *mux, uint8_t address, uint8_t reset_pin);

// Connect `channel` to the I2C bus.
// Returns false if the channel does not exist or the switch does not acknowledge.
bool select_channel(const Mux *mux, uint8_t channel);

// Disconnect every channel. Returns false if the switch does not acknowledge.
bool disable_all(const Mux *mux);

// Pulse RESET low, which disconnects every channel
void reset(const Mux *mux);

} // namespace TCA9548A

#endif // TCA9548A_H
