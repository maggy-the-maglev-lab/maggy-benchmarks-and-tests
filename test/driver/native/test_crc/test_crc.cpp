/*
 * Unit tests for TMAG5170_CRC4.
 */

/* Includes ------------------------------------------------------------*/
#include "TMAG5170_Registers.h"

#include <unity.h>


/* Helpers -------------------------------------------------------------*/

// CRC-4 by polynomial long division: (seed * x^32 + frame * x^4) mod (x^4 + x + 1)
static uint8_t CRC4_long_division(uint32_t word) {
  uint64_t value = ((uint64_t)(word & 0xFFFFFFF0UL) << 4) ^ ((uint64_t)TMAG5170_CRC_SEED << 32);

  for (int8_t i = 35; i >= 4; --i) {
    if ((value >> i) & 0x01) {
      value ^= (uint64_t)0x13 << (i - 4);
    }
  }

  return (uint8_t)(value & 0x0F);
}

static void ToFrame(uint32_t word, uint8_t frame[4]) {
  frame[0] = (uint8_t)(word >> 24);
  frame[1] = (uint8_t)(word >> 16);
  frame[2] = (uint8_t)(word >> 8);
  frame[3] = (uint8_t)word;
}


/* Tests ---------------------------------------------------------------*/

// Writing 0Fh 00h 04h 07h sets TEST_CONFIG.CRC_DIS, i.e. the CRC of 0x0F000400 is 0x7
static void test_CRC4_check_value(void) {
  uint8_t frame[4];
  ToFrame(0x0F000400UL, frame);
  TEST_ASSERT_EQUAL_HEX8(0x7, TMAG5170::CRC4(frame));
}

static void test_CRC4_ignores_crc_field(void) {
  uint8_t frame[4];
  ToFrame(0x0F000400UL, frame);
  for (uint8_t nibble = 0; nibble <= 0x0F; ++nibble) {
    frame[3] = nibble; // low byte of the frame is 0x00
    TEST_ASSERT_EQUAL_HEX8(0x7, TMAG5170::CRC4(frame));
  }
}

static void test_CRC4_matches_long_division(void) {
  const uint32_t words[] = {
    0x00000000UL,
    0xFFFFFFF0UL,
    0x80000000UL,
    0x00000010UL,
    0x0F000400UL,
    0x8B000000UL,
    0x01234560UL,
    0xDEADBEE0UL,
    0x7FFFFFF0UL,
    0xA5A5A5A0UL
  };
  uint8_t frame[4];

  for (uint32_t word : words) {
    ToFrame(word, frame);
    TEST_ASSERT_EQUAL_HEX8(CRC4_long_division(word), TMAG5170::CRC4(frame));
  }

  // Walk a pseudo-random sequence of frames (xorshift32)
  uint32_t state = 0x12345678UL;
  for (uint16_t n = 0; n < 1000; ++n) {
    state ^= state << 13;
    state ^= state >> 17;
    state ^= state << 5;
    ToFrame(state, frame);
    TEST_ASSERT_EQUAL_HEX8(CRC4_long_division(state), TMAG5170::CRC4(frame));
  }
}

// A generator polynomial with more than one term detects every single-bit error
static void test_CRC4_detects_single_bit_errors(void) {
  const uint32_t word = 0x0F000400UL;
  uint8_t        frame[4];

  for (uint8_t bit = 4; bit < 32; ++bit) {
    ToFrame(word ^ (1UL << bit), frame);
    TEST_ASSERT_NOT_EQUAL(0x7, TMAG5170::CRC4(frame));
  }
}


/* Runner --------------------------------------------------------------*/

void setUp(void) {}
void tearDown(void) {}

int main(void) {
  UNITY_BEGIN();

  RUN_TEST(test_CRC4_check_value);
  RUN_TEST(test_CRC4_ignores_crc_field);
  RUN_TEST(test_CRC4_matches_long_division);
  RUN_TEST(test_CRC4_detects_single_bit_errors);

  return UNITY_END();
}
