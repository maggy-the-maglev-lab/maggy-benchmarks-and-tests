/*
 * Update-rate tests for board 4.4.0-rc.1
 *
 * Measures how long it takes to read the sensors, and whether all 5 can be read at TARGET_RATE_HZ.
 * Times are measured with the Cortex-M7 cycle counter and include the conversion to mT.
 */

/* Includes ------------------------------------------------------------*/
#include "TMAG5170.h"
#include "boards/board_v4_4_0_rc_1.h"

#include <Arduino.h>
#include <stdio.h>
#include <unity.h>

namespace BOARD = BOARD_V4_4_0_RC_1;

/* Settings ------------------------------------------------------------*/

using TMAG5170::Sensor;
using TMAG5170::Status;
using Revision = BOARD::Sensor_Revision;
using Range    = Revision::Range;

// Rate at which all sensors must be read
constexpr uint32_t TARGET_RATE_HZ = 5000;
constexpr uint32_t PERIOD_US      = 1'000'000 / TARGET_RATE_HZ;

// 3-axis conversion rate at 1x averaging (10 ksps, DEVICE_CONFIG.CONV_AVG, datasheet section 7.6.1).
// Each conversion must finish within one period, or the next read returns the previous result.
constexpr uint32_t CONVERSION_RATE_HZ = 10'000;
static_assert(CONVERSION_RATE_HZ >= TARGET_RATE_HZ, "1x averaging cannot convert at TARGET_RATE_HZ");

// Reads timed per test
constexpr uint16_t NUM_READS = 1000;

// Periods run by the fixed-rate test: 1 s at TARGET_RATE_HZ
constexpr uint32_t NUM_PERIODS = TARGET_RATE_HZ;

constexpr Range RANGE = Range::PM_300mT;


/* Helpers -------------------------------------------------------------*/

struct TimeStats {
  uint32_t count;
  uint32_t min_cycles;
  uint32_t max_cycles;
  uint64_t sum_cycles;
};

static TimeStats empty_time_stats(void) { return {0, UINT32_MAX, 0, 0}; }

static void add_time(TimeStats *stats, uint32_t cycles) {
  ++stats->count;
  stats->min_cycles = min(stats->min_cycles, cycles);
  stats->max_cycles = max(stats->max_cycles, cycles);
  stats->sum_cycles += cycles;
}

static double cycles_to_us(double cycles) { return cycles * 1e6 / F_CPU_ACTUAL; }

static void print_time_stats(const char *label, const TimeStats &stats) {
  char message[96];
  snprintf(
    message,
    sizeof(message),
    "%s [us] min %.1f, mean %.1f, max %.1f",
    label,
    cycles_to_us(stats.min_cycles),
    cycles_to_us((double)stats.sum_cycles / stats.count),
    cycles_to_us(stats.max_cycles)
  );
  TEST_MESSAGE(message);
}

static Sensor<Revision> default_configuration(void) {
  Sensor<Revision> config = {
    .magnetic_channels    = TMAG5170::MagneticChannels::XYZ,
    .x_range              = RANGE,
    .y_range              = RANGE,
    .z_range              = RANGE,
    .trigger_mode         = TMAG5170::TriggerMode::SPI,
    .conversion_averaging = TMAG5170::ConversionAveraging::X1,
    .operating_mode       = TMAG5170::OperatingMode::ACTIVE_TRIGGER,
  };
  return config;
}

// Initialise every sensor into `drivers` (indexed like BOARD::SENSORS)
static void require_all_initialized(Sensor<Revision> drivers[BOARD::NUM_SENSORS]) {
  for (uint8_t i = 0; i < BOARD::NUM_SENSORS; ++i) {
    drivers[i]          = default_configuration();
    const Status status = TMAG5170::init_sensor(&drivers[i], BOARD::SENSORS[i].cs_pin);

    char message[48];
    snprintf(message, sizeof(message), "init %s: %s", BOARD::SENSORS[i].ref, TMAG5170::status_name(status));
    TEST_ASSERT_EQUAL_MESSAGE(Status::OK, status, message);
  }
}

// Read every sensor once; returns the number of failed reads
static uint8_t read_all(const Sensor<Revision> drivers[BOARD::NUM_SENSORS]) {
  uint8_t failed = 0;

  for (uint8_t i = 0; i < BOARD::NUM_SENSORS; ++i) {
    TMAG5170::Reading reading;
    if (TMAG5170::get_magfield_mT(&drivers[i], &reading) != Status::OK) {
      ++failed;
    }
  }
  return failed;
}


/* Tests ---------------------------------------------------------------*/

// Time of one sensor read (3 SPI frames). Reads are one period apart, so each conversion has finished
// before the next read. If these were run back to back, a conversion could finish mid-read (MIXED_CONVERSIONS).
static void test_read_one_sensor(void) {
  Sensor<Revision> drivers[BOARD::NUM_SENSORS];
  require_all_initialized(drivers);

  const Sensor<Revision> &driver = drivers[BOARD::Sensor_Position::CENTRE];
  TimeStats               stats  = empty_time_stats();

  for (uint16_t n = 0; n < NUM_READS; ++n) {
    TMAG5170::Reading reading;

    delayMicroseconds(PERIOD_US);
    const uint32_t start  = ARM_DWT_CYCCNT;
    const Status   status = TMAG5170::get_magfield_mT(&driver, &reading);
    add_time(&stats, ARM_DWT_CYCCNT - start);

    TEST_ASSERT_EQUAL_MESSAGE(Status::OK, status, TMAG5170::status_name(status));
  }

  print_time_stats("one sensor", stats);
}

// Worst-case time to read all sensors must fit in one period
static void test_read_all_sensors_within_period(void) {
  Sensor<Revision> drivers[BOARD::NUM_SENSORS];
  require_all_initialized(drivers);

  TimeStats stats  = empty_time_stats();
  uint32_t  failed = 0;

  for (uint16_t n = 0; n < NUM_READS; ++n) {
    delayMicroseconds(PERIOD_US);
    const uint32_t start = ARM_DWT_CYCCNT;
    failed += read_all(drivers);
    add_time(&stats, ARM_DWT_CYCCNT - start);
  }

  print_time_stats("all sensors", stats);

  char message[64];
  snprintf(message, sizeof(message), "max rate from worst case: %.0f Hz", 1e6 / cycles_to_us(stats.max_cycles));
  TEST_MESSAGE(message);

  TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, failed, "failed reads");
  TEST_ASSERT_TRUE_MESSAGE(
    cycles_to_us(stats.max_cycles) < PERIOD_US,
    "reading all sensors takes longer than one period"
  );
}

// Test for
static void test_fixed_rate_loop(void) {
  Sensor<Revision> drivers[BOARD::NUM_SENSORS];
  require_all_initialized(drivers);

  const uint32_t period_cycles = F_CPU_ACTUAL / TARGET_RATE_HZ;
  TimeStats      busy          = empty_time_stats();
  TimeStats      lateness      = empty_time_stats();
  uint32_t       overruns      = 0;
  uint32_t       failed        = 0;
  uint32_t       deadline      = ARM_DWT_CYCCNT + period_cycles;

  for (uint32_t n = 0; n < NUM_PERIODS; ++n) {
    // Busy-wait until the next deadline, which should keep the loop at (or at least very close to)
    // the target frequency
    // Differences of cycle counts stay correct when the 32-bit counter wraps
    // (every ~7 s at 600 MHz since each clock period is about 1.667 ns)
    while ((int32_t)(ARM_DWT_CYCCNT - deadline) < 0) {
    }

    const uint32_t start = ARM_DWT_CYCCNT;
    add_time(&lateness, start - deadline);
    failed += read_all(drivers);
    add_time(&busy, ARM_DWT_CYCCNT - start);

    deadline += period_cycles;
    if ((int32_t)(ARM_DWT_CYCCNT - deadline) > 0) {
      ++overruns;
    }
  }

  print_time_stats("busy per period", busy);
  print_time_stats("start lateness", lateness);

  char message[64];
  snprintf(message, sizeof(message), "worst-case load: %.0f %%", 100.0 * busy.max_cycles / period_cycles);
  TEST_MESSAGE(message);

  TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, failed, "failed reads");
  TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, overruns, "periods that overran");
}


/* Runner --------------------------------------------------------------*/

void setUp(void) {}
void tearDown(void) {}

void setup() {
  UNITY_BEGIN();

  char message[48];
  snprintf(message, sizeof(message), "Target board: %s, target rate %lu Hz", BOARD::NAME, TARGET_RATE_HZ);
  TEST_MESSAGE(message);

  RUN_TEST(test_read_one_sensor);
  RUN_TEST(test_read_all_sensors_within_period);
  RUN_TEST(test_fixed_rate_loop);

  UNITY_END();
}

void loop() {}
