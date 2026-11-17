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

using TMAG5170::Sensor;
using TMAG5170::Status;
using Revision = BOARD::SensorRevision;
using Range    = Revision::Range;

// A revision that is not fitted, which initialisation must reject
using Wrong_Revision = TMAG5170::TMAG5170A1;
static_assert(!std::is_same<Revision, Wrong_Revision>::value, "Wrong_Revision must differ from the fitted revision");

constexpr Range RANGES[] = {Range::PM_75mT, Range::PM_150mT, Range::PM_300mT};

// Sensor under test
constexpr uint8_t CS_PIN = BOARD::SENSORS[BOARD::MagSensorPosition::CENTRE].cs_pin;

// Samples taken when checking that readings update
constexpr uint16_t NUM_SAMPLES = 100;

// Longer than one 3-axis conversion at 1x averaging (10 ksps, DEVICE_CONFIG.CONV_AVG, datasheet section 7.6.1)
constexpr uint32_t SAMPLE_PERIOD_US = 1000;

// Reads attempted in continuous mode before a whole conversion set must have been read
constexpr uint8_t MAX_READ_ATTEMPTS = 10;


/* Helpers -------------------------------------------------------------*/

template <typename R> static Sensor<R> default_configuration(void) {
  Sensor<R> config = {
    .magnetic_channels    = TMAG5170::MagneticChannels::XYZ,
    .trigger_mode         = TMAG5170::TriggerMode::SPI,
    .conversion_averaging = TMAG5170::ConversionAveraging::X1,
    .operating_mode       = TMAG5170::OperatingMode::ACTIVE_TRIGGER,
  };
  return config;
}

// In continuous mode, conversions run independently of the reads, so one can finish between the X, Y and Z
// frames of a read. The driver reports that as MIXED_CONVERSIONS, and the read is retried. In trigger modes a
// mixed read is a fault, so it is returned.
static Status read_whole_set(const Sensor<Revision> *sensor, TMAG5170::Reading *reading) {
  Status status = get_magfield_mT(sensor, reading);

  for (uint8_t attempt = 1; attempt < MAX_READ_ATTEMPTS; ++attempt) {
    if (status != Status::MIXED_CONVERSIONS || sensor->operating_mode != TMAG5170::OperatingMode::ACTIVE_MEASURE) {
      break;
    }
    status = get_magfield_mT(sensor, reading);
  }
  return status;
}

static void assert_successful_initialization_and_read(Sensor<Revision> *sensor, const char *config_name) {
  char              message[64];
  TMAG5170::Reading reading;
  Status            status;

  status = init_sensor(sensor, CS_PIN);
  snprintf(message, sizeof(message), "init, %s: %s", config_name, status_name(status));
  TEST_ASSERT_EQUAL_MESSAGE(Status::OK, status, message);

  status = get_magfield_mT(sensor, &reading);
  snprintf(message, sizeof(message), "read, %s: %s", config_name, status_name(status));
  TEST_ASSERT_EQUAL_MESSAGE(Status::OK, status, message);
}

// A result that never changes means no new conversions are being made.
// Relies on the noise being above 1 LSB: measured 0.10-0.17 mT at 1x averaging, against 9.2 uT/LSB at 300 mT.
static void assert_readings_update(const Sensor<Revision> *sensor) {
  TMAG5170::Reading first;
  TMAG5170::Reading reading;
  bool              changed[3] = {false, false, false};
  Status            status;

  delayMicroseconds(SAMPLE_PERIOD_US);
  status = read_whole_set(sensor, &first);
  TEST_ASSERT_EQUAL_MESSAGE(Status::OK, status, status_name(status));

  for (uint16_t n = 0; n < NUM_SAMPLES; ++n) {
    delayMicroseconds(SAMPLE_PERIOD_US);
    status = read_whole_set(sensor, &reading);
    TEST_ASSERT_EQUAL_MESSAGE(Status::OK, status, status_name(status));
    changed[0] = changed[0] || (reading.x_mT != first.x_mT);
    changed[1] = changed[1] || (reading.y_mT != first.y_mT);
    changed[2] = changed[2] || (reading.z_mT != first.z_mT);
    Serial.printf("X: %.3f, Y: %.3f, Z: %.3f\n", reading.x_mT, reading.y_mT, reading.z_mT);
  }

  TEST_ASSERT_TRUE_MESSAGE(changed[0], "X result never changed");
  TEST_ASSERT_TRUE_MESSAGE(changed[1], "Y result never changed");
  TEST_ASSERT_TRUE_MESSAGE(changed[2], "Z result never changed");
}


/* Initialisation ------------------------------------------------------*/

static void test_initialization_rejects_wrong_revision(void) {
  Sensor<Wrong_Revision> sensor = default_configuration<Wrong_Revision>();
  const Status           status = init_sensor(&sensor, CS_PIN);
  TEST_ASSERT_EQUAL_MESSAGE(Status::WRONG_REVISION, status, status_name(status));
}

static void test_successful_initialization(void) {
  Sensor<Revision> sensor = default_configuration<Revision>();
  assert_successful_initialization_and_read(&sensor, "default config");
}

// Each axis has its own range field in SENSOR_CONFIG, so every combination must work
static void test_every_range_combination(void) {
  for (Range x : RANGES) {
    for (Range y : RANGES) {
      for (Range z : RANGES) {
        char config[32];
        snprintf(config, sizeof(config), "X/Y/Z_RANGE %u/%u/%u", (unsigned)x, (unsigned)y, (unsigned)z);

        Sensor<Revision> sensor = default_configuration<Revision>();
        sensor.x_range          = x;
        sensor.y_range          = y;
        sensor.z_range          = z;
        assert_successful_initialization_and_read(&sensor, config);
      }
    }
  }
}

static void test_every_averaging_method(void) {
  using TMAG5170::ConversionAveraging;
  const ConversionAveraging averaging[] = {
    ConversionAveraging::X1,
    ConversionAveraging::X2,
    ConversionAveraging::X4,
    ConversionAveraging::X8,
    ConversionAveraging::X16,
    ConversionAveraging::X32
  };

  for (ConversionAveraging avg : averaging) {
    char config[32];
    snprintf(config, sizeof(config), "CONV_AVG %u", (unsigned)avg);

    TMAG5170::Sensor<Revision> sensor = default_configuration<Revision>();
    sensor.conversion_averaging       = avg;
    assert_successful_initialization_and_read(&sensor, config);
  }
}


/* Conversion triggering -----------------------------------------------*/

static void test_read_updates_with_spi_trigger(void) {
  TMAG5170::Sensor<Revision> sensor = default_configuration<Revision>();
  const TMAG5170::Status     status = TMAG5170::init_sensor(&sensor, CS_PIN);
  TEST_ASSERT_EQUAL_MESSAGE(TMAG5170::Status::OK, status, TMAG5170::status_name(status));
  assert_readings_update(&sensor);
}

static void test_read_updates_with_cs_trigger(void) {
  TMAG5170::Sensor<Revision> sensor = default_configuration<Revision>();
  sensor.trigger_mode               = TMAG5170::TriggerMode::CS;
  const TMAG5170::Status status     = TMAG5170::init_sensor(&sensor, CS_PIN);
  TEST_ASSERT_EQUAL_MESSAGE(TMAG5170::Status::OK, status, TMAG5170::status_name(status));
  assert_readings_update(&sensor);
}

static void test_read_updates_in_continuous_mode(void) {
  TMAG5170::Sensor<Revision> sensor = default_configuration<Revision>();
  sensor.operating_mode             = TMAG5170::OperatingMode::ACTIVE_MEASURE;
  const TMAG5170::Status status     = TMAG5170::init_sensor(&sensor, CS_PIN);
  TEST_ASSERT_EQUAL_MESSAGE(TMAG5170::Status::OK, status, TMAG5170::status_name(status));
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
