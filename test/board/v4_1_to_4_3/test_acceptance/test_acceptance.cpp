/*
 * Acceptance test for a board 4.1-4.3
 *
 * These tests are designed to verify that a board is in working condition,
 * not how performant it is. The board revision and fitted sensor are set by the environment (see platformio.ini).
 */

/* Includes ------------------------------------------------------------*/
#include "INA214.h"

#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <unity.h>

#if defined(BOARD_REVISION_4_1)
#include "boards/board_v4_1.h"
namespace BOARD = BOARD_V4_1;
#elif defined(BOARD_REVISION_4_2)
#include "boards/board_v4_2.h"
namespace BOARD = BOARD_V4_2;
#elif defined(BOARD_REVISION_4_3)
#include "boards/board_v4_3.h"
namespace BOARD = BOARD_V4_3;
#else
#error "Set the board revision with -D BOARD_REVISION_4_1, -D BOARD_REVISION_4_2 or -D BOARD_REVISION_4_3"
#endif

namespace Mag = BOARD::MagDriver;

static_assert(!BOARD::USES_MUX, "The tests do not select mux channels yet");


/* Settings ------------------------------------------------------------*/

using MagStatus          = Mag::Status;
using MagSensor_Info     = BOARD::MagSensor;
using CurrentSensor_Info = BOARD::CurrentSensor;

// Samples read per test
constexpr uint16_t NUM_SAMPLES = 1000;

// Time between reads. In master controlled mode each read starts the next measurement, which must be done by
// the next read.
constexpr uint32_t SAMPLE_PERIOD_US = 1000;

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
  uint16_t  new_frames; // Reads whose frame counter differs from the read before
  Stats     axis[3];
};

static Mag::Sensor mag_default_configuration(void) {
  Mag::Sensor config = {
    .power_mode              = Mag::PowerMode::MASTER_CONTROLLED,
    .temperature_measurement = Mag::TemperatureMeasurement::DISABLED,
  };
  return config;
}

static void mag_require_initialization(void) {
  const Mag::Sensor config = mag_default_configuration();
  const MagStatus   status = Mag::init_sensor(&config);

  if (status != MagStatus::OK) {
    char message[48];
    snprintf(message, sizeof(message), "init failed: %s", status_name(status));
    TEST_IGNORE_MESSAGE(message);
  }
}

static MagSamples mag_read_samples(uint16_t count) {
  MagSamples samples    = {0, 0, MagStatus::OK, 0, {}};
  double     sum[3]     = {0.0, 0.0, 0.0};
  double     sum_sq[3]  = {0.0, 0.0, 0.0};
  int16_t    last_frame = -1;

  for (Stats &a : samples.axis) {
    a = {INFINITY, -INFINITY, 0.0, 0.0};
  }

  for (uint16_t n = 0; n < count; ++n) {
    Mag::Reading reading;

    // Collect sample
    delayMicroseconds(SAMPLE_PERIOD_US);
    const MagStatus status = Mag::get_magfield_mT(&reading);
    if (status != MagStatus::OK) {
      if (samples.failed == 0) {
        samples.first_error = status;
      }
      ++samples.failed;
      continue;
    }

    if (last_frame >= 0 && reading.frame_count != last_frame) {
      ++samples.new_frames;
    }
    last_frame = reading.frame_count;

    // Calculate stats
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

// Initialise the sensor and read NUM_SAMPLES
static MagSamples mag_require_samples(void) {
  mag_require_initialization();
  const MagSamples samples = mag_read_samples(NUM_SAMPLES);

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

// I2C communication and configuration
static void mag_test_init(const MagSensor_Info &sensor) {
  (void)sensor;
  const Mag::Sensor config = mag_default_configuration();
  const MagStatus   status = Mag::init_sensor(&config);
  TEST_ASSERT_EQUAL_MESSAGE(MagStatus::OK, status, status_name(status));
}

// Every read succeeds; prints the statistics as a record of the board
static void mag_test_read(const MagSensor_Info &sensor) {
  mag_require_initialization();
  const MagSamples samples = mag_read_samples(NUM_SAMPLES);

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
  (void)sensor;
  const MagSamples samples = mag_require_samples();

  for (uint8_t axis = 0; axis < 3; ++axis) {
    char message[32];
    snprintf(message, sizeof(message), "%c saturated", AXIS_NAMES[axis]);
    TEST_ASSERT_TRUE_MESSAGE(samples.axis[axis].max < Mag::code_mT(0x7FF), message);
    TEST_ASSERT_TRUE_MESSAGE(samples.axis[axis].min > Mag::code_mT(0x800), message);
  }
}

// The frame counter advances once per measurement, so a counter that never changes means no new measurements
// are being made. Unlike the results, it does not rely on the noise being above 1 LSB.
static void mag_test_readings_update(const MagSensor_Info &sensor) {
  (void)sensor;
  const MagSamples samples = mag_require_samples();
  TEST_ASSERT_TRUE_MESSAGE(samples.new_frames > 0, "frame counter never changed");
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


/* Runner --------------------------------------------------------------*/

void setUp(void) {}
void tearDown(void) {}

void setup() {
  UNITY_BEGIN();

  char board[48];
  snprintf(board, sizeof(board), "Target board: %s", BOARD::NAME);
  TEST_MESSAGE(board);

  for (const MagSensor_Info &sensor : BOARD::SENSORS) {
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
