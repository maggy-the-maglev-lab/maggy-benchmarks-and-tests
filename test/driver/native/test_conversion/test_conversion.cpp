/*
 * Unit tests for TMAG5170::full_scale_mT and TMAG5170_Code_mT.
 */

/* Includes ------------------------------------------------------------*/
#include "TMAG5170.h"
#include "TMAG5170_Registers.h"

#include <unity.h>

using TMAG5170::TMAG5170A1;
using TMAG5170::TMAG5170A2;


/* Helpers -------------------------------------------------------------*/

template <typename Range> static void assert_code_mT(Range range) {
  const double full_scale = TMAG5170::full_scale_mT(range);

  TEST_ASSERT_EQUAL_DOUBLE(0.0, code_mT(0x0000, range));
  TEST_ASSERT_EQUAL_DOUBLE(full_scale * 32767.0 / 32768.0, code_mT(0x7FFF, range));
  TEST_ASSERT_EQUAL_DOUBLE(-full_scale, code_mT(0x8000, range));
  TEST_ASSERT_EQUAL_DOUBLE(full_scale / 2.0, code_mT(0x4000, range));
  TEST_ASSERT_EQUAL_DOUBLE(-full_scale / 32768.0, code_mT(0xFFFF, range));
}


/* Tests ---------------------------------------------------------------*/

// Full-scale ranges from the X/Y/Z_RANGE fields of SENSOR_CONFIG (datasheet section 7.6.1)
static void test_full_scale_mT_A1(void) {
  TEST_ASSERT_EQUAL_DOUBLE(50.0, TMAG5170::full_scale_mT(TMAG5170A1::Range::PM_50mT));
  TEST_ASSERT_EQUAL_DOUBLE(25.0, TMAG5170::full_scale_mT(TMAG5170A1::Range::PM_25mT));
  TEST_ASSERT_EQUAL_DOUBLE(100.0, TMAG5170::full_scale_mT(TMAG5170A1::Range::PM_100mT));
}

static void test_full_scale_mT_A2(void) {
  TEST_ASSERT_EQUAL_DOUBLE(150.0, TMAG5170::full_scale_mT(TMAG5170A2::Range::PM_150mT));
  TEST_ASSERT_EQUAL_DOUBLE(75.0, TMAG5170::full_scale_mT(TMAG5170A2::Range::PM_75mT));
  TEST_ASSERT_EQUAL_DOUBLE(300.0, TMAG5170::full_scale_mT(TMAG5170A2::Range::PM_300mT));
}

static void test_code_mT_A1(void) {
  assert_code_mT(TMAG5170A1::Range::PM_50mT);
  assert_code_mT(TMAG5170A1::Range::PM_25mT);
  assert_code_mT(TMAG5170A1::Range::PM_100mT);
}

static void test_code_mT_A2(void) {
  assert_code_mT(TMAG5170A2::Range::PM_150mT);
  assert_code_mT(TMAG5170A2::Range::PM_75mT);
  assert_code_mT(TMAG5170A2::Range::PM_300mT);
}


/* Runner --------------------------------------------------------------*/

void setUp(void) {}
void tearDown(void) {}

int main(void) {
  UNITY_BEGIN();

  RUN_TEST(test_full_scale_mT_A1);
  RUN_TEST(test_full_scale_mT_A2);
  RUN_TEST(test_code_mT_A1);
  RUN_TEST(test_code_mT_A2);

  return UNITY_END();
}
