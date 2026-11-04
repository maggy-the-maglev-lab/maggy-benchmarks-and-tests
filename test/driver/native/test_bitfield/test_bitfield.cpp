/*
 * Unit tests for TMAG5170_FieldMask, TMAG5170_FieldSet and TMAG5170_FieldGet.
 */

/* Includes ------------------------------------------------------------*/
#include <unity.h>
#include "TMAG5170_Registers.h"


/* Tests ---------------------------------------------------------------*/

static void test_FieldMask_edges(void) {
  TEST_ASSERT_EQUAL_HEX16(0x0001, TMAG5170_FieldMask({0, 0}));
  TEST_ASSERT_EQUAL_HEX16(0x8000, TMAG5170_FieldMask({15, 15}));
  TEST_ASSERT_EQUAL_HEX16(0xFFFF, TMAG5170_FieldMask({15, 0}));
  TEST_ASSERT_EQUAL_HEX16(0x7000, TMAG5170_FieldMask(DEVICE_CONFIG::CONV_AVG));
  TEST_ASSERT_EQUAL_HEX16(0x03C0, TMAG5170_FieldMask(SENSOR_CONFIG::MAG_CH_EN));
}

static void test_FieldSet_FieldGet_round_trip(void) {
  const bitfield field = DEVICE_CONFIG::CONV_AVG;

  for (uint16_t value = 0; value <= 0x7; ++value) {
    const uint16_t reg = TMAG5170_FieldSet(field, value);
    TEST_ASSERT_EQUAL_HEX16(value << 12, reg);
    TEST_ASSERT_EQUAL_HEX16(value, TMAG5170_FieldGet(field, reg));
  }
}

static void test_FieldSet_truncates_to_width(void) {
  TEST_ASSERT_EQUAL_HEX16(0x7000, TMAG5170_FieldSet(DEVICE_CONFIG::CONV_AVG, 0xFF));
  TEST_ASSERT_EQUAL_HEX16(0x0000, TMAG5170_FieldSet(DEVICE_CONFIG::CONV_AVG, 0x8));
}

static void test_FieldSet_accepts_enum(void) {
  TEST_ASSERT_EQUAL_HEX16(0x0020, TMAG5170_FieldSet(SENSOR_CONFIG::Z_RANGE, TMAG5170A2::Range::PM_300mT));
  TEST_ASSERT_EQUAL_HEX16(0x0004, TMAG5170_FieldSet(SENSOR_CONFIG::Y_RANGE, TMAG5170A1::Range::PM_25mT));
}

static void test_FieldGet_ignores_other_bits(void) {
  TEST_ASSERT_EQUAL_HEX16(0x7, TMAG5170_FieldGet(DEVICE_CONFIG::CONV_AVG, 0xFFFF));
  TEST_ASSERT_EQUAL_HEX16(0x0, TMAG5170_FieldGet(DEVICE_CONFIG::CONV_AVG, 0x8FFF));
}


/* Runner --------------------------------------------------------------*/

void setUp(void) {}
void tearDown(void) {}

int main(void) {
  UNITY_BEGIN();

  RUN_TEST(test_FieldMask_edges);
  RUN_TEST(test_FieldSet_FieldGet_round_trip);
  RUN_TEST(test_FieldSet_truncates_to_width);
  RUN_TEST(test_FieldSet_accepts_enum);
  RUN_TEST(test_FieldGet_ignores_other_bits);

  return UNITY_END();
}
