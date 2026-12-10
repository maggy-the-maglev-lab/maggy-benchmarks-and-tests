/*
 * TLV493D-A1B6 register map, parity and conversions.
 *
 * Author: Theodor Johansson (tajohans@ntnu.no)
 *
 * Register layout from Infineon's TLV493D-A1B6 Arduino library:
 *   https://github.com/Infineon/TLV493D-A1B6-3DMagnetic-Sensor
 *   Copyright (c) 2018 Infineon Technologies AG
 */

#ifndef TLV493D_REGISTERS_H
#define TLV493D_REGISTERS_H

#include "TLV493D.h"

#include <stdint.h>

namespace TLV493D {

// Register map
struct bitfield {
  uint8_t msb;
  uint8_t lsb;
};

// clang-format off

/*  Read registers  */

namespace BX {
constexpr uint8_t  ADDRESS = 0x0;
constexpr bitfield BX_MSB  = {7, 0}; // Bx[11:4]
} // namespace BX

namespace BY {
constexpr uint8_t  ADDRESS = 0x1;
constexpr bitfield BY_MSB  = {7, 0}; // By[11:4]
} // namespace BY

namespace BZ {
constexpr uint8_t  ADDRESS = 0x2;
constexpr bitfield BZ_MSB  = {7, 0}; // Bz[11:4]
} // namespace BZ

namespace TEMP {
constexpr uint8_t  ADDRESS  = 0x3;
constexpr bitfield TEMP_MSB = {7, 4}; // Temp[11:8]
constexpr bitfield FRM      = {3, 2}; // Frame counter
constexpr bitfield CH       = {1, 0}; // Channel
} // namespace TEMP

namespace BX2 {
constexpr uint8_t  ADDRESS = 0x4;
constexpr bitfield BX_LSB  = {7, 4}; // Bx[3:0]
constexpr bitfield BY_LSB  = {3, 0}; // By[3:0]
} // namespace BX2

namespace BZ2 {
constexpr uint8_t  ADDRESS = 0x5;
constexpr bitfield PD      = {4, 4}; // Power-down flag: Bx, By, Bz and Temp conversions completed
constexpr bitfield BZ_LSB  = {3, 0}; // Bz[3:0]
} // namespace BZ2

namespace TEMP2 {
constexpr uint8_t  ADDRESS  = 0x6;
constexpr bitfield TEMP_LSB = {7, 0}; // Temp[7:0]
} // namespace TEMP2

namespace FACTSET1 {
constexpr uint8_t  ADDRESS = 0x7;
constexpr bitfield RES     = {4, 3}; // Factory setting for MOD1.RES
} // namespace FACTSET1

namespace FACTSET2 {
constexpr uint8_t  ADDRESS = 0x8;
constexpr bitfield RES     = {7, 0}; // Factory setting for RES2.RES
} // namespace FACTSET2

namespace FACTSET3 {
constexpr uint8_t  ADDRESS = 0x9;
constexpr bitfield RES     = {4, 0}; // Factory setting for MOD2.RES
} // namespace FACTSET3

/*  Write registers. Every reserved field (RES) must be written with its factory setting.  */

namespace RES1 {
constexpr uint8_t  ADDRESS = 0x0;
//                 RESERVED = {7, 0};
} // namespace RES1

namespace MOD1 {
constexpr uint8_t  ADDRESS   = 0x1;
constexpr bitfield P         = {7, 7}; // Parity
constexpr bitfield IICADDR   = {6, 5};
constexpr bitfield RES       = {4, 3};
constexpr bitfield INT       = {2, 2}; // Interrupt pulse on SCL/INT after each measurement
constexpr bitfield FAST      = {1, 1};
constexpr bitfield LOW_POWER = {0, 0}; // LOW in the datasheet, which clashes with Arduino's LOW
} // namespace MOD1

namespace RES2 {
constexpr uint8_t  ADDRESS = 0x2;
constexpr bitfield RES     = {7, 0};
} // namespace RES2

namespace MOD2 {
constexpr uint8_t  ADDRESS = 0x3;
constexpr bitfield T       = {7, 7}; // Temperature measurement disabled
constexpr bitfield LP      = {6, 6}; // Low-power period
constexpr bitfield PT      = {5, 5}; // Parity test enabled
constexpr bitfield RES     = {4, 0};
} // namespace MOD2

// clang-format on


/*  Bitfield access  */
static constexpr uint8_t fieldmask(bitfield field) {
  return (uint8_t)(((1U << (field.msb - field.lsb + 1)) - 1U) << field.lsb);
}

template <typename T> static constexpr uint8_t set_field(bitfield field, T value) {
  return (uint8_t)(((uint8_t)value << field.lsb) & fieldmask(field));
}

static constexpr uint8_t get_field(bitfield field, uint8_t reg) {
  return (uint8_t)((reg & fieldmask(field)) >> field.lsb);
}

/*  FAST and LOW (MOD1) and LP (MOD2) of each power mode, as set by Infineon's library  */
struct Mode_Bits {
  uint8_t fast;
  uint8_t low_power;
  uint8_t lp;
};

static constexpr Mode_Bits mode_bits(PowerMode mode) {
  switch (mode) {
  case PowerMode::FAST:
    return {1, 0, 0};
  case PowerMode::LOW_POWER:
    return {0, 1, 1};
  case PowerMode::ULTRA_LOW_POWER:
    return {0, 1, 0};
  case PowerMode::MASTER_CONTROLLED:
    return {1, 1, 1};
  default:
    return {0, 0, 0};
  }
}

// Parity bit P (MOD1 bit 7) for the four write registers
static constexpr uint8_t parity_bit(const uint8_t tx[NUM_WRITE_REGISTERS]) {
  uint8_t x = tx[RES1::ADDRESS] ^ (tx[MOD1::ADDRESS] & ~fieldmask(MOD1::P)) ^ tx[RES2::ADDRESS] ^ tx[MOD2::ADDRESS];
  x ^= x >> 4;
  x ^= x >> 2;
  x ^= x >> 1;
  return (x & 0x01) ? 0 : 1;
}

// Magnetic resolution of the 12-bit results [mT/LSB]
constexpr double MT_PER_LSB = 0.098;

// Sign-extend a 12-bit two's complement result
static constexpr int16_t sign_extend_12(uint16_t code) {
  return (int16_t)((code & 0x0800) ? (code | 0xF000) : (code & 0x0FFF));
}

// Convert a 12-bit two's complement Bx/By/Bz result to [mT]
static constexpr double code_mT(uint16_t code) { return sign_extend_12(code) * MT_PER_LSB; }

// 12-bit Bx, By and Bz results from read registers 0H-5H
static inline uint16_t rx_bx(const uint8_t rx[MAGFIELD_READ_LENGTH]) {
  return (uint16_t)((get_field(BX::BX_MSB, rx[BX::ADDRESS]) << 4) | get_field(BX2::BX_LSB, rx[BX2::ADDRESS]));
}

static inline uint16_t rx_by(const uint8_t rx[MAGFIELD_READ_LENGTH]) {
  return (uint16_t)((get_field(BY::BY_MSB, rx[BY::ADDRESS]) << 4) | get_field(BX2::BY_LSB, rx[BX2::ADDRESS]));
}

static inline uint16_t rx_bz(const uint8_t rx[MAGFIELD_READ_LENGTH]) {
  return (uint16_t)((get_field(BZ::BZ_MSB, rx[BZ::ADDRESS]) << 4) | get_field(BZ2::BZ_LSB, rx[BZ2::ADDRESS]));
}

// FRM, the rolling 2-bit frame counter, from read register 3H
static inline uint8_t rx_frame_count(const uint8_t rx[MAGFIELD_READ_LENGTH]) {
  return get_field(TEMP::FRM, rx[TEMP::ADDRESS]);
}

// Checks whether the sensor had completed all of its measurement when `rx` was read.
// Since the sensor has no shadow registers, a read during a measurement can mix results of two
// measurements.
static inline bool rx_measurement_finished(const uint8_t rx[MAGFIELD_READ_LENGTH]) {
  return get_field(TEMP::CH, rx[TEMP::ADDRESS]) == 0;
}

} // namespace TLV493D

#endif // TLV493D_REGISTERS_H
