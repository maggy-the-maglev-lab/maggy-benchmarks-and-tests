/*
 * Driver tests against a real TMAG5170A2 on board 4.4.0-rc.1: revision check, every range and averaging
 * setting, and conversion triggering. Runs on the centre sensor.
 */

/* Includes ------------------------------------------------------------*/
#include <Arduino.h>
#include <stdio.h>
#include <type_traits>
#include <unity.h>

#include "TMAG5170.h"
#include "boards/board_v4_4_0_rc_1.h"

namespace BOARD = BOARD_V4_4_0_RC_1;


/* Settings ------------------------------------------------------------*/

using Revision = BOARD::Sensor_Revision;
using Range    = Revision::Range;

// A revision that is not fitted, which initialisation must reject
using Wrong_Revision = TMAG5170A1;
static_assert(!std::is_same<Revision, Wrong_Revision>::value, "Wrong_Revision must differ from the fitted revision");

constexpr Range RANGES[] = {Range::PM_75mT, Range::PM_150mT, Range::PM_300mT};

// Sensor under test
constexpr uint8_t CS_PIN = BOARD::SENSORS[BOARD::Sensor_Position::CENTRE].cs_pin;

// Samples taken when checking that readings update
constexpr uint16_t NUM_SAMPLES = 100;

// Longer than one 3-axis conversion at 1x averaging (10 ksps, DEVICE_CONFIG.CONV_AVG, datasheet section 7.6.1)
constexpr uint32_t SAMPLE_PERIOD_US = 1000;


/* Helpers -------------------------------------------------------------*/

template <typename R> static TMAG5170_Sensor<R> default_configuration(void) {
  TMAG5170_Sensor<R> config = {
    .magnetic_channels    = TMAG5170_Magnetic_Channels::XYZ,
    .trigger_mode         = TMAG5170_Trigger_Mode::SPI,
    .conversion_averaging = TMAG5170_Conversion_Averaging::X1,
    .operating_mode       = TMAG5170_Operating_Mode::ACTIVE_TRIGGER,
  };
  return config;
}

static void assert_successful_initialization_and_read(TMAG5170_Sensor<Revision> *sensor, const char *config_name) {
  char            message[64];
  double          bx, by, bz;
  TMAG5170_Status status;

  status = TMAG5170_InitSensor(sensor, CS_PIN);
  snprintf(message, sizeof(message), "init, %s: %s", config_name, TMAG5170_StatusName(status));
  TEST_ASSERT_EQUAL_MESSAGE(TMAG5170_Status::OK, status, message);

  status = TMAG5170_GetMagField_mT(sensor, &bx, &by, &bz);
  snprintf(message, sizeof(message), "read, %s: %s", config_name, TMAG5170_StatusName(status));
  TEST_ASSERT_EQUAL_MESSAGE(TMAG5170_Status::OK, status, message);
}

// A result that never changes means no new conversions are being made.
// Relies on the noise being above 1 LSB: measured 0.10-0.17 mT at 1x averaging, against 9.2 uT/LSB at 300 mT.
static void assert_readings_update(const TMAG5170_Sensor<Revision> *sensor) {
  double          first[3], b[3];
  bool            changed[3] = {false, false, false};
  TMAG5170_Status status;

  delayMicroseconds(SAMPLE_PERIOD_US);
  status = TMAG5170_GetMagField_mT(sensor, &first[0], &first[1], &first[2]);
  TEST_ASSERT_EQUAL_MESSAGE(TMAG5170_Status::OK, status, TMAG5170_StatusName(status));

  for (uint16_t n = 0; n < NUM_SAMPLES; ++n) {
    delayMicroseconds(SAMPLE_PERIOD_US);
    status = TMAG5170_GetMagField_mT(sensor, &b[0], &b[1], &b[2]);
    TEST_ASSERT_EQUAL_MESSAGE(TMAG5170_Status::OK, status, TMAG5170_StatusName(status));
    for (uint8_t axis = 0; axis < 3; ++axis) {
      changed[axis] = changed[axis] || (b[axis] != first[axis]);
    }
    Serial.printf("X: %.3f, Y: %.3f, Z: %.3f\n", b[0], b[1], b[2]);
  }

  TEST_ASSERT_TRUE_MESSAGE(changed[0], "X result never changed");
  TEST_ASSERT_TRUE_MESSAGE(changed[1], "Y result never changed");
  TEST_ASSERT_TRUE_MESSAGE(changed[2], "Z result never changed");
}


/* Initialisation ------------------------------------------------------*/

static void test_initialization_rejects_wrong_revision(void) {
  TMAG5170_Sensor<Wrong_Revision> sensor = default_configuration<Wrong_Revision>();
  const TMAG5170_Status           status = TMAG5170_InitSensor(&sensor, CS_PIN);
  TEST_ASSERT_EQUAL_MESSAGE(TMAG5170_Status::WRONG_REVISION, status, TMAG5170_StatusName(status));
}

static void test_successful_initialization(void) {
  TMAG5170_Sensor<Revision> sensor = default_configuration<Revision>();
  assert_successful_initialization_and_read(&sensor, "default config");
}

// Each axis has its own range field in SENSOR_CONFIG, so every combination must work
static void test_every_range_combination(void) {
  for (Range x : RANGES) {
    for (Range y : RANGES) {
      for (Range z : RANGES) {
        char config[32];
        snprintf(config, sizeof(config), "X/Y/Z_RANGE %u/%u/%u", (unsigned)x, (unsigned)y, (unsigned)z);

        TMAG5170_Sensor<Revision> sensor = default_configuration<Revision>();
        sensor.x_range                   = x;
        sensor.y_range                   = y;
        sensor.z_range                   = z;
        assert_successful_initialization_and_read(&sensor, config);
      }
    }
  }
}

static void test_every_averaging_method(void) {
  const TMAG5170_Conversion_Averaging averaging[] = {
    TMAG5170_Conversion_Averaging::X1,
    TMAG5170_Conversion_Averaging::X2,
    TMAG5170_Conversion_Averaging::X4,
    TMAG5170_Conversion_Averaging::X8,
    TMAG5170_Conversion_Averaging::X16,
    TMAG5170_Conversion_Averaging::X32
  };

  for (TMAG5170_Conversion_Averaging avg : averaging) {
    char config[32];
    snprintf(config, sizeof(config), "CONV_AVG %u", (unsigned)avg);

    TMAG5170_Sensor<Revision> sensor = default_configuration<Revision>();
    sensor.conversion_averaging      = avg;
    assert_successful_initialization_and_read(&sensor, config);
  }
}


/* Conversion triggering -----------------------------------------------*/

static void test_read_updates_with_spi_trigger(void) {
  TMAG5170_Sensor<Revision> sensor = default_configuration<Revision>();
  const TMAG5170_Status     status = TMAG5170_InitSensor(&sensor, CS_PIN);
  TEST_ASSERT_EQUAL_MESSAGE(TMAG5170_Status::OK, status, TMAG5170_StatusName(status));
  assert_readings_update(&sensor);
}

static void test_read_updates_with_cs_trigger(void) {
  TMAG5170_Sensor<Revision> sensor = default_configuration<Revision>();
  sensor.trigger_mode              = TMAG5170_Trigger_Mode::CS;
  const TMAG5170_Status status     = TMAG5170_InitSensor(&sensor, CS_PIN);
  TEST_ASSERT_EQUAL_MESSAGE(TMAG5170_Status::OK, status, TMAG5170_StatusName(status));
  assert_readings_update(&sensor);
}

static void test_read_updates_in_continuous_mode(void) {
  TMAG5170_Sensor<Revision> sensor = default_configuration<Revision>();
  sensor.operating_mode            = TMAG5170_Operating_Mode::ACTIVE_MEASURE;
  const TMAG5170_Status status     = TMAG5170_InitSensor(&sensor, CS_PIN);
  TEST_ASSERT_EQUAL_MESSAGE(TMAG5170_Status::OK, status, TMAG5170_StatusName(status));
  assert_readings_update(&sensor);
}


/* Runner --------------------------------------------------------------*/

void setUp(void) {}
void tearDown(void) {}

void setup() {
  UNITY_BEGIN();

  char board[32];
  snprintf(board, sizeof(board), "Target board: %s", BOARD::NAME);
  TEST_MESSAGE(board);

  RUN_TEST(test_initialization_rejects_wrong_revision);
  RUN_TEST(test_successful_initialization);
  RUN_TEST(test_every_range_combination);
  RUN_TEST(test_every_averaging_method);

  RUN_TEST(test_read_updates_with_spi_trigger);
  RUN_TEST(test_read_updates_with_cs_trigger);
  RUN_TEST(test_read_updates_in_continuous_mode);

  UNITY_END();
}

void loop() {}
