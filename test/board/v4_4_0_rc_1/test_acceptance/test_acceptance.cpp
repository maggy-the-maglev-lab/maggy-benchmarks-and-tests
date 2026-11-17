/*
 * Acceptance test for a new board 4.4.0-rc.1
 *
 * These tests are designed to verify that a new board is in working condition,
 * not how performant it is.
 */

/* Includes ------------------------------------------------------------*/
#include "INA214.h"
#include "TMAG5170.h"
#include "TMAG5170_Registers.h"
#include "boards/board_v4_4_0_rc_1.h"

#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <unity.h>

namespace BOARD = BOARD_V4_4_0_RC_1;


/* Settings ------------------------------------------------------------*/

template <typename T>
using MagSensor = TMAG5170::Sensor<T>;
using MagStatus = TMAG5170::Status;

using MagRevision        = BOARD::SensorRevision;
using MagRange           = MagRevision::Range;
using MagSensor_Info     = BOARD::MagSensor;
using CurrentSensor_Info = BOARD::CurrentSensor;

// Samples read per test
constexpr uint16_t NUM_SAMPLES = 1000;

// Longer than one 3-axis conversion at 1x averaging (10 ksps, DEVICE_CONFIG.CONV_AVG, datasheet section 7.6.1)
constexpr uint32_t SAMPLE_PERIOD_US = 1000;

// Widest range, so the permanent magnets do not saturate the sensors
constexpr MagRange MAG_RANGE = MagRange::PM_300mT;

// Time a pulled-down line is given to rise on its pull-up once released
constexpr uint32_t PULL_UP_SETTLE_US = 100;

// Largest mean current accepted as zero
constexpr double ZERO_CURRENT_TOLERANCE_A = 0.01;

static const char AXIS_NAMES[3] = {'X', 'Y', 'Z'};


/* Helpers -------------------------------------------------------------*/

struct Stats {
  double min;
  double max;
  double mean;
  double std;
};

struct MagSamples {
  uint16_t  count;
  uint16_t  failed;
  MagStatus first_error;
  Stats     axis[3];
};

static MagSensor<MagRevision> mag_default_configuration(void) {
  MagSensor<MagRevision> config = {
    .magnetic_channels    = TMAG5170::MagneticChannels::XYZ,
    .x_range              = MAG_RANGE,
    .y_range              = MAG_RANGE,
    .z_range              = MAG_RANGE,
    .trigger_mode         = TMAG5170::TriggerMode::SPI,
    .conversion_averaging = TMAG5170::ConversionAveraging::X1,
    .operating_mode       = TMAG5170::OperatingMode::ACTIVE_TRIGGER,
  };
  return config;
}

static MagSensor<MagRevision> mag_require_initialization(const MagSensor_Info &sensor) {
  MagSensor<MagRevision> driver = mag_default_configuration();
  const MagStatus        status = TMAG5170::init_sensor(&driver, sensor.cs_pin);

  if (status != MagStatus::OK) {
    char message[48];
    snprintf(message, sizeof(message), "init failed: %s", status_name(status));
    TEST_IGNORE_MESSAGE(message);
  }
  return driver;
}

static MagSamples mag_read_samples(const MagSensor<MagRevision> *driver, uint16_t count) {
  MagSamples samples   = {0, 0, MagStatus::OK, {}};
  double     sum[3]    = {0.0, 0.0, 0.0};
  double     sum_sq[3] = {0.0, 0.0, 0.0};

  for (Stats &a : samples.axis) {
    a = {INFINITY, -INFINITY, 0.0, 0.0};
  }

  for (uint16_t n = 0; n < count; ++n) {
    TMAG5170::Reading reading;

    delayMicroseconds(SAMPLE_PERIOD_US);
    const MagStatus status = get_magfield_mT(driver, &reading);
    if (status != MagStatus::OK) {
      if (samples.failed == 0) {
        samples.first_error = status;
      }
      ++samples.failed;
      continue;
    }

    const double b[3] = {reading.x_mT, reading.y_mT, reading.z_mT};
    ++samples.count;
    for (uint8_t axis = 0; axis < 3; ++axis) {
      samples.axis[axis].min = fmin(samples.axis[axis].min, b[axis]);
      samples.axis[axis].max = fmax(samples.axis[axis].max, b[axis]);
      sum[axis] += b[axis];
      sum_sq[axis] += b[axis] * b[axis];
    }
  }

  for (uint8_t axis = 0; axis < 3 && samples.count > 0; ++axis) {
    samples.axis[axis].mean = sum[axis] / samples.count;
    samples.axis[axis].std =
      sqrt(fmax(0.0, sum_sq[axis] / samples.count - samples.axis[axis].mean * samples.axis[axis].mean));
  }
  return samples;
}

// Initialise a sensor and read NUM_SAMPLES, skipping the test if it cannot
static MagSamples mag_require_samples(const MagSensor_Info &sensor) {
  const MagSensor<MagRevision> driver  = mag_require_initialization(sensor);
  const MagSamples             samples = mag_read_samples(&driver, NUM_SAMPLES);

  if (samples.count == 0) {
    TEST_IGNORE_MESSAGE("no sample read without error");
  }
  return samples;
}

// Read `count` samples of one current sensor
static Stats read_currents(const INA214::Sensor *driver, uint16_t count) {
  Stats  stats  = {INFINITY, -INFINITY, 0.0, 0.0};
  double sum    = 0.0;
  double sum_sq = 0.0;

  for (uint16_t n = 0; n < count; ++n) {
    delayMicroseconds(SAMPLE_PERIOD_US);
    const double current = INA214::get_current_A(driver);

    stats.min = fmin(stats.min, current);
    stats.max = fmax(stats.max, current);
    sum += current;
    sum_sq += current * current;
  }

  stats.mean = sum / count;
  stats.std  = sqrt(fmax(0.0, sum_sq / count - stats.mean * stats.mean));
  return stats;
}

// Run one test against one sensor (magnetic or current), named <name>_<reference designator>.
// Does what Unity's RUN_TEST does (UnityDefaultTestRun), but passes the sensor to the test.
template <typename Part>
static void test_sensor(void (*test)(const Part &), const char *name, const Part &sensor, int line) {
  char full_name[48];
  snprintf(full_name, sizeof(full_name), "%s_%s", name, sensor.ref);

  Unity.CurrentTestName       = full_name;
  Unity.CurrentTestLineNumber = (UNITY_LINE_TYPE)line;
  Unity.NumberOfTests++;
  UNITY_CLR_DETAILS();
  UNITY_EXEC_TIME_START();
  if (TEST_PROTECT()) {
    setUp();
    test(sensor);
  }
  if (TEST_PROTECT()) {
    tearDown();
  }
  UNITY_EXEC_TIME_STOP();
  UnityConcludeTest();
}


/* Sensors -------------------------------------------------------------*/

// Pull CS low, release it, and check that its pull-up brings it back high
static void mag_test_cs_pulled_up(const MagSensor_Info &sensor) {
  pinMode(sensor.cs_pin, OUTPUT);
  digitalWrite(sensor.cs_pin, LOW);
  delayMicroseconds(PULL_UP_SETTLE_US);
  pinMode(sensor.cs_pin, INPUT);
  delayMicroseconds(PULL_UP_SETTLE_US);

  TEST_ASSERT_EQUAL_MESSAGE(HIGH, digitalRead(sensor.cs_pin), "CS low: not pulled up");
}

// SPI communication and CRC both ways, the fitted revision, and config readback
static void mag_test_init(const MagSensor_Info &sensor) {
  MagSensor<MagRevision> driver = mag_default_configuration();
  const MagStatus        status = TMAG5170::init_sensor(&driver, sensor.cs_pin);
  TEST_ASSERT_EQUAL_MESSAGE(MagStatus::OK, status, status_name(status));
}

// Every read succeeds; prints the statistics as a record of the board
static void mag_test_read(const MagSensor_Info &sensor) {
  const MagSensor<MagRevision> driver  = mag_require_initialization(sensor);
  const MagSamples             samples = mag_read_samples(&driver, NUM_SAMPLES);

  if (samples.count > 0) {
    char message[96];
    snprintf(
      message,
      sizeof(message),
      "%s mean [mT] %.3f %.3f %.3f, std [mT] %.4f %.4f %.4f",
      sensor.ref,
      samples.axis[0].mean,
      samples.axis[1].mean,
      samples.axis[2].mean,
      samples.axis[0].std,
      samples.axis[1].std,
      samples.axis[2].std
    );
    TEST_MESSAGE(message);
  }

  char message[48];
  snprintf(message, sizeof(message), "failed reads, first: %s", status_name(samples.first_error));
  TEST_ASSERT_EQUAL_UINT16_MESSAGE(0, samples.failed, message);
}

// A sample at either end of the code range may have been clipped
static void mag_test_not_saturated(const MagSensor_Info &sensor) {
  const MagSamples samples = mag_require_samples(sensor);

  for (uint8_t axis = 0; axis < 3; ++axis) {
    char message[32];
    snprintf(message, sizeof(message), "%c saturated", AXIS_NAMES[axis]);
    TEST_ASSERT_TRUE_MESSAGE(samples.axis[axis].max < TMAG5170::code_mT(0x7FFF, MAG_RANGE), message);
    TEST_ASSERT_TRUE_MESSAGE(samples.axis[axis].min > TMAG5170::code_mT(0x8000, MAG_RANGE), message);
  }
}

// If all samples have the same min and max, it is safe to assume that they are the same sample.
// This is, of course, given that the noise is larger than 1 LSB (for the A2 we have 9.2 uT/LSB at 300 mT).
static void mag_test_readings_update(const MagSensor_Info &sensor) {
  const MagSamples samples = mag_require_samples(sensor);

  for (uint8_t axis = 0; axis < 3; ++axis) {
    char message[32];
    snprintf(message, sizeof(message), "%c result never changed", AXIS_NAMES[axis]);
    TEST_ASSERT_TRUE_MESSAGE(samples.axis[axis].max > samples.axis[axis].min, message);
  }
}


/* Current sensors -----------------------------------------------------*/

// Tests that when no current is sent through the solenoids, they should report within a tolerance of
// zero amps (measuring 1.65 volts)
static void curr_test_zero_current(const CurrentSensor_Info &sensor) {
  INA214::Sensor driver = {.shunt_ohm = BOARD::CURRENT_SHUNT_OHM, .reference_V = BOARD::CURRENT_REFERENCE_V};
  INA214::init_sensor(&driver, sensor.pin);

  const Stats stats = read_currents(&driver, NUM_SAMPLES);

  char message[96];
  snprintf(
    message,
    sizeof(message),
    "%s mean [mA] %.1f, std [mA] %.2f, min [mA] %.1f, max [mA] %.1f",
    sensor.ref,
    1e3 * stats.mean,
    1e3 * stats.std,
    1e3 * stats.min,
    1e3 * stats.max
  );
  TEST_MESSAGE(message);

  TEST_ASSERT_TRUE_MESSAGE(fabs(stats.mean) < ZERO_CURRENT_TOLERANCE_A, "current with the solenoid drivers off");
}

/* Board ---------------------------------------------------------------*/

// Initialise every sensor (which writes ALERT_CONFIG = 0), so no sensor should hold ALERT low.
// ALERT is only ever pulled low or released (open-drain), never driven high.
static void test_alert_pulled_up(void) {
  for (const MagSensor_Info &sensor : BOARD::SENSORS) {
    MagSensor<MagRevision> driver = mag_default_configuration();
    (void)TMAG5170::init_sensor(&driver, sensor.cs_pin); // failures are reported by test_init
    const uint16_t  alert_config = set_field(TMAG5170::SYSTEM_CONFIG::TRIGGER_MODE, TMAG5170::TriggerMode::ALERT);
    const MagStatus status =
      TMAG5170::write_verify_register(driver.cs_pin, TMAG5170::SYSTEM_CONFIG::ADDRESS, alert_config);
    TEST_ASSERT_EQUAL(MagStatus::OK, status);
  }

  pinMode(BOARD::ALERT_PIN, OUTPUT_OPENDRAIN);
  digitalWrite(BOARD::ALERT_PIN, LOW);
  delayMicroseconds(PULL_UP_SETTLE_US);
  pinMode(BOARD::ALERT_PIN, INPUT);
  delayMicroseconds(PULL_UP_SETTLE_US);

  TEST_ASSERT_EQUAL_MESSAGE(HIGH, digitalRead(BOARD::ALERT_PIN), "ALERT low: not pulled up");
}


/* Runner --------------------------------------------------------------*/

void setUp(void) {}
void tearDown(void) {}

void setup() {
  UNITY_BEGIN();

  char board[32];
  snprintf(board, sizeof(board), "Target board: %s", BOARD::NAME);
  TEST_MESSAGE(board);

  RUN_TEST(test_alert_pulled_up);

  for (const MagSensor_Info &sensor : BOARD::SENSORS) {
    test_sensor(mag_test_cs_pulled_up, "mag_test_cs_pulled_up", sensor, __LINE__);
    test_sensor(mag_test_init, "mag_test_init", sensor, __LINE__);
    test_sensor(mag_test_read, "mag_test_read", sensor, __LINE__);
    test_sensor(mag_test_not_saturated, "mag_test_not_saturated", sensor, __LINE__);
    test_sensor(mag_test_readings_update, "mag_test_readings_update", sensor, __LINE__);
  }

  for (const CurrentSensor_Info &sensor : BOARD::CURRENT_SENSORS) {
    test_sensor(curr_test_zero_current, "test_zero_current", sensor, __LINE__);
  }

  UNITY_END();
}

void loop() {}
