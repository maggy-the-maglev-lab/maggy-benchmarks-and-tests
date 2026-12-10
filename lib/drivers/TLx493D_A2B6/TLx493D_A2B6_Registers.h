/*
 * TLx493D-A2B6 register map, parity and conversions.
 *
 * Author: Theodor Johansson (tajohans@ntnu.no)
 *
 * Register layout from Infineon's XENSIV TLx493D Arduino library:
 *   https://github.com/Infineon/arduino-xensiv-3d-magnetic-sensor-tlx493d
 *   Copyright (c) 2024 Infineon Technologies AG
 */

#ifndef TLX493D_A2B6_REGISTERS_H
#define TLX493D_A2B6_REGISTERS_H

#include "TLx493D_A2B6.h"

#include <stdint.h>

namespace TLx493D_A2B6 {

// Register map
struct bitfield {
  uint8_t msb;
  uint8_t lsb;
};

// clang-format off

/*  Results and diagnosis (read only)  */

namespace BX {
constexpr uint8_t  ADDRESS = 0x00;
constexpr bitfield BX_MSB  = {7, 0}; // Bx[11:4]
} // namespace BX

namespace BY {
constexpr uint8_t  ADDRESS = 0x01;
constexpr bitfield BY_MSB  = {7, 0}; // By[11:4]
} // namespace BY

namespace BZ {
constexpr uint8_t  ADDRESS = 0x02;
constexpr bitfield BZ_MSB  = {7, 0}; // Bz[11:4]
} // namespace BZ

namespace TEMP {
constexpr uint8_t  ADDRESS  = 0x03;
constexpr bitfield TEMP_MSB = {7, 0}; // Temp[11:4]
} // namespace TEMP

namespace BX2 {
constexpr uint8_t  ADDRESS = 0x04;
constexpr bitfield BX_LSB  = {7, 4}; // Bx[3:0]
constexpr bitfield BY_LSB  = {3, 0}; // By[3:0]
} // namespace BX2

namespace TEMP2 {
constexpr uint8_t  ADDRESS  = 0x05;
constexpr bitfield TEMP_LSB = {7, 6}; // Temp[3:2]
constexpr bitfield ID       = {5, 4}; // Copy of MOD1.IICADR
constexpr bitfield BZ_LSB   = {3, 0}; // Bz[3:0]
} // namespace TEMP2

namespace DIAG {
constexpr uint8_t  ADDRESS = 0x06;
constexpr bitfield P       = {7, 7}; // Bus parity of 00H-05H
constexpr bitfield FF      = {6, 6}; // Fuse parity flag, 1 = FP correct
constexpr bitfield CF      = {5, 5}; // Configuration parity flag, 1 = CP correct
constexpr bitfield T       = {4, 4}; // Test mode flag, must be 0
constexpr bitfield PD3     = {3, 3}; // Bz and Temp conversions completed
constexpr bitfield PD0     = {2, 2}; // Bx and By conversions completed
constexpr bitfield FRM     = {1, 0}; // Frame counter
} // namespace DIAG

/*  Configuration (read and write). 07H-0FH and 14H-15H are reserved and not used.  */

namespace CONFIG {
constexpr uint8_t  ADDRESS = 0x10;
constexpr bitfield DT      = {7, 7}; // Temperature measurement disabled
constexpr bitfield AM      = {6, 6}; // Angular measurement, Bz disabled
constexpr bitfield TRIG    = {5, 4}; // ADC trigger on read
constexpr bitfield X2      = {3, 3}; // Short range, double sensitivity
constexpr bitfield TL_MAG  = {2, 1}; // Temperature compensation of the magnetic results
constexpr bitfield CP      = {0, 0}; // Configuration parity
} // namespace CONFIG

namespace MOD1 {
constexpr uint8_t  ADDRESS = 0x11;
constexpr bitfield FP      = {7, 7}; // Fuse parity
constexpr bitfield IICADR  = {6, 5}; // I2C address, 00 = 35H (A0)
constexpr bitfield PR      = {4, 4}; // 1-byte read mode
constexpr bitfield CA      = {3, 3}; // Collision avoidance disabled
constexpr bitfield INT     = {2, 2}; // Interrupt pulse on SCL/INT disabled
constexpr bitfield MODE    = {1, 0}; // Power mode
} // namespace MOD1

namespace RES {
constexpr uint8_t  ADDRESS = 0x12;
//                 RESERVED = {7, 0};
} // namespace RES

// Only bit 7 of MOD2 is PRD on the A2B6
namespace MOD2 {
constexpr uint8_t  ADDRESS = 0x13;
constexpr bitfield PRD     = {7, 7}; // Update rate in low power mode, 0 = fast
} // namespace MOD2

namespace VER {
constexpr uint8_t  ADDRESS = 0x16;
constexpr bitfield TYPE    = {5, 4};
constexpr bitfield HWV     = {3, 0}; // Hardware version
} // namespace VER

// clang-format on


// Bitfield access
static constexpr uint8_t fieldmask(bitfield field) {
  return (uint8_t)(((1U << (field.msb - field.lsb + 1)) - 1U) << field.lsb);
}

template <typename T> static constexpr uint8_t set_field(bitfield field, T value) {
  return (uint8_t)(((uint8_t)value << field.lsb) & fieldmask(field));
}

static constexpr uint8_t get_field(bitfield field, uint8_t reg) {
  return (uint8_t)((reg & fieldmask(field)) >> field.lsb);
}

// TRIG of each power mode. In master controlled mode the read that passes register 05H starts the next
// measurement
static constexpr uint8_t trigger_bits(PowerMode mode) { return (mode == PowerMode::MASTER_CONTROLLED) ? 0x2 : 0x0; }

// Parity
static constexpr uint8_t odd_number_of_ones(uint8_t x) {
  x ^= x >> 4;
  x ^= x >> 2;
  x ^= x >> 1;
  return x & 0x01;
}

// Fuse parity FP (MOD1 bit 7): odd parity over MOD1 and PRD. The value of FP in `mod1` is ignored
static constexpr uint8_t fuse_parity_bit(uint8_t mod1, uint8_t mod2) {
  return odd_number_of_ones((uint8_t)((mod1 & ~fieldmask(MOD1::FP)) ^ (mod2 & fieldmask(MOD2::PRD)))) ? 0 : 1;
}

// Configuration parity CP (CONFIG bit 0): even parity over CONFIG. The value of CP in `config` is ignored
static constexpr uint8_t config_parity_bit(uint8_t config) {
  return odd_number_of_ones((uint8_t)(config & ~fieldmask(CONFIG::CP)));
}

// Bus parity P (Diag bit 7): odd parity over read registers 00H-05H
static inline uint8_t bus_parity_bit(const uint8_t rx[MAGFIELD_READ_LENGTH]) {
  uint8_t x = 0;
  for (uint8_t i = BX::ADDRESS; i <= TEMP2::ADDRESS; ++i) {
    x ^= rx[i];
  }
  return odd_number_of_ones(x) ? 0 : 1;
}

// Magnetic sensitivity in full range (X2 = 0) [LSB/mT]
constexpr double LSB_PER_MT = 7.7;

// Sign-extend a 12-bit two's complement result
static constexpr int16_t sign_extend_12(uint16_t code) {
  return (int16_t)((code & 0x0800) ? (code | 0xF000) : (code & 0x0FFF));
}

// Convert a 12-bit two's complement Bx/By/Bz result to [mT], in full range
static constexpr double code_mT(uint16_t code) { return sign_extend_12(code) / LSB_PER_MT; }

// 12-bit Bx, By and Bz results from read registers 00H-05H
static inline uint16_t rx_bx(const uint8_t rx[MAGFIELD_READ_LENGTH]) {
  return (uint16_t)((get_field(BX::BX_MSB, rx[BX::ADDRESS]) << 4) | get_field(BX2::BX_LSB, rx[BX2::ADDRESS]));
}

static inline uint16_t rx_by(const uint8_t rx[MAGFIELD_READ_LENGTH]) {
  return (uint16_t)((get_field(BY::BY_MSB, rx[BY::ADDRESS]) << 4) | get_field(BX2::BY_LSB, rx[BX2::ADDRESS]));
}

static inline uint16_t rx_bz(const uint8_t rx[MAGFIELD_READ_LENGTH]) {
  return (uint16_t)((get_field(BZ::BZ_MSB, rx[BZ::ADDRESS]) << 4) | get_field(TEMP2::BZ_LSB, rx[TEMP2::ADDRESS]));
}

// FRM, the rolling 2-bit frame counter, from the diagnosis register
static inline uint8_t rx_frame_count(const uint8_t rx[MAGFIELD_READ_LENGTH]) {
  return get_field(DIAG::FRM, rx[DIAG::ADDRESS]);
}

} // namespace TLx493D_A2B6

#endif // TLX493D_A2B6_REGISTERS_H
