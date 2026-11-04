/*
 * Unit tests for TMAG5170_FullScale_mT and TMAG5170_Code_mT.
 */

/* Includes ------------------------------------------------------------*/
#include <unity.h>
#include "TMAG5170_Registers.h"


/* Helpers -------------------------------------------------------------*/

template <typename Range> static void AssertCode_mT(Range range) {
  const double full_scale = TMAG5170_FullScale_mT(range);

  TEST_ASSERT_EQUAL_DOUBLE(0.0, TMAG5170_Code_mT(0x0000, range));
  TEST_ASSERT_EQUAL_DOUBLE(full_scale * 32767.0 / 32768.0, TMAG5170_Code_mT(0x7FFF, range));
  TEST_ASSERT_EQUAL_DOUBLE(-full_scale, TMAG5170_Code_mT(0x8000, range));
  TEST_ASSERT_EQUAL_DOUBLE(full_scale / 2.0, TMAG5170_Code_mT(0x4000, range));
  TEST_ASSERT_EQUAL_DOUBLE(-full_scale / 32768.0, TMAG5170_Code_mT(0xFFFF, range));
}


/* Tests ---------------------------------------------------------------*/

// Full-scale ranges from the X/Y/Z_RANGE fields of SENSOR_CONFIG (datasheet section 7.6.1)
static void test_FullScale_mT_A1(void) {
  TEST_ASSERT_EQUAL_DOUBLE(50.0, TMAG5170_FullScale_mT(TMAG5170A1::Range::PM_50mT));
  TEST_ASSERT_EQUAL_DOUBLE(25.0, TMAG5170_FullScale_mT(TMAG5170A1::Range::PM_25mT));
  TEST_ASSERT_EQUAL_DOUBLE(100.0, TMAG5170_FullScale_mT(TMAG5170A1::Range::PM_100mT));
}

static void test_FullScale_mT_A2(void) {
  TEST_ASSERT_EQUAL_DOUBLE(150.0, TMAG5170_FullScale_mT(TMAG5170A2::Range::PM_150mT));
  TEST_ASSERT_EQUAL_DOUBLE(75.0, TMAG5170_FullScale_mT(TMAG5170A2::Range::PM_75mT));
  TEST_ASSERT_EQUAL_DOUBLE(300.0, TMAG5170_FullScale_mT(TMAG5170A2::Range::PM_300mT));
}

static void test_Code_mT_A1(void) {
  AssertCode_mT(TMAG5170A1::Range::PM_50mT);
  AssertCode_mT(TMAG5170A1::Range::PM_25mT);
  AssertCode_mT(TMAG5170A1::Range::PM_100mT);
}

static void test_Code_mT_A2(void) {
  AssertCode_mT(TMAG5170A2::Range::PM_150mT);
  AssertCode_mT(TMAG5170A2::Range::PM_75mT);
  AssertCode_mT(TMAG5170A2::Range::PM_300mT);
}


/* Runner --------------------------------------------------------------*/

void setUp(void) {}
void tearDown(void) {}

int main(void) {
  UNITY_BEGIN();

  RUN_TEST(test_FullScale_mT_A1);
  RUN_TEST(test_FullScale_mT_A2);
  RUN_TEST(test_Code_mT_A1);
  RUN_TEST(test_Code_mT_A2);

  return UNITY_END();
}
