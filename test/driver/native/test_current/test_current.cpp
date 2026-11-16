/*
 * Unit tests for INA214::code_V and INA214::code_A.
 */

/* Includes ------------------------------------------------------------*/
#include "INA214.h"

#include <unity.h>

using INA214::Sensor;

constexpr Sensor SENSOR = {
  .pin         = 0,
  .shunt_ohm   = 0.015,
  .reference_V = INA214::ADC_REFERENCE_V / 2.0,
};

constexpr uint16_t MAX_CODE = (1U << INA214::ADC_RESOLUTION_BITS) - 1;
constexpr uint16_t MID_CODE = 1U << (INA214::ADC_RESOLUTION_BITS - 1);

// Current corresponding to one ADC step
constexpr double STEP_A = INA214::ADC_REFERENCE_V / (MAX_CODE + 1) / (INA214::GAIN * SENSOR.shunt_ohm);


/* Tests ---------------------------------------------------------------*/

static void test_code_V(void) {
  TEST_ASSERT_EQUAL_DOUBLE(0.0, INA214::code_V(0));
  TEST_ASSERT_EQUAL_DOUBLE(INA214::ADC_REFERENCE_V / 2.0, INA214::code_V(MID_CODE));
  TEST_ASSERT_EQUAL_DOUBLE(INA214::ADC_REFERENCE_V * MAX_CODE / (MAX_CODE + 1), INA214::code_V(MAX_CODE));
}

// An output at the reference means no voltage across the shunt
static void test_code_A_zero_at_reference(void) { TEST_ASSERT_EQUAL_DOUBLE(0.0, INA214::code_A(MID_CODE, SENSOR)); }

// Half the ADC range on either side of the reference: 1.65 V / (100 * 15 mOhm) = 1.1 A
static void test_code_A_full_scale(void) {
  TEST_ASSERT_EQUAL_DOUBLE(-1.1, INA214::code_A(0, SENSOR));
  TEST_ASSERT_EQUAL_DOUBLE(1.1 - STEP_A, INA214::code_A(MAX_CODE, SENSOR));
}

static void test_code_A_sign_follows_output(void) {
  TEST_ASSERT_EQUAL_DOUBLE(STEP_A, INA214::code_A(MID_CODE + 1, SENSOR));
  TEST_ASSERT_EQUAL_DOUBLE(-STEP_A, INA214::code_A(MID_CODE - 1, SENSOR));
}

// The same output over twice the shunt is half the current
static void test_code_A_scales_with_shunt(void) {
  const Sensor doubled = {
    .pin         = 0,
    .shunt_ohm   = 2.0 * SENSOR.shunt_ohm,
    .reference_V = SENSOR.reference_V,
  };
  TEST_ASSERT_EQUAL_DOUBLE(INA214::code_A(MAX_CODE, SENSOR) / 2.0, INA214::code_A(MAX_CODE, doubled));
}

// A reference away from the middle moves the zero with it
static void test_code_A_follows_reference(void) {
  const Sensor shifted = {
    .pin         = 0,
    .shunt_ohm   = SENSOR.shunt_ohm,
    .reference_V = INA214::code_V(MID_CODE + 10),
  };
  TEST_ASSERT_EQUAL_DOUBLE(0.0, INA214::code_A(MID_CODE + 10, shifted));
  TEST_ASSERT_EQUAL_DOUBLE(-10.0 * STEP_A, INA214::code_A(MID_CODE, shifted));
}


/* Runner --------------------------------------------------------------*/

void setUp(void) {}
void tearDown(void) {}

int main(void) {
  UNITY_BEGIN();

  RUN_TEST(test_code_V);
  RUN_TEST(test_code_A_zero_at_reference);
  RUN_TEST(test_code_A_full_scale);
  RUN_TEST(test_code_A_sign_follows_output);
  RUN_TEST(test_code_A_scales_with_shunt);
  RUN_TEST(test_code_A_follows_reference);

  return UNITY_END();
}
