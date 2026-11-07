/*
 * Update-rate tests for board 4.4.0-rc.1
 *
 * Measures how long it takes to read the sensors, and whether all 5 can be read at TARGET_RATE_HZ
 * Takes into account different trigger modes:
 * - By SPI (each read starts that sensor's next conversion)
 * - By one ALERT pulse shared by all sensors.
 * Every read is checked for freshness with SET_COUNT, which counts up by one for every completed conversion.
 *   This 3-bit counter is also automatically included with every SPI transaction.
 * Times are measured with the Cortex-M7 cycle counter and include the conversion to mT.
 */

/* Includes ------------------------------------------------------------*/
#include "TMAG5170.h"
#include "boards/board_v4_4_0_rc_1.h"

#include <Arduino.h>
#include <stdio.h>
#include <string.h>
#include <unity.h>

namespace BOARD = BOARD_V4_4_0_RC_1;

/* Settings ------------------------------------------------------------*/

using TMAG5170::Reading;
using TMAG5170::Sensor;
using TMAG5170::Status;
using TMAG5170::TriggerMode;
using Revision = BOARD::Sensor_Revision;
using Range    = Revision::Range;

// Rate at which all sensors must be read
constexpr uint32_t TARGET_RATE_HZ = 5000;
constexpr uint32_t PERIOD_US      = 1'000'000 / TARGET_RATE_HZ;

// 3-axis conversion rate at 1x averaging (10 ksps, DEVICE_CONFIG.CONV_AVG, datasheet section 7.6.1).
// Each conversion must finish within one period, or the next read returns the previous result.
constexpr uint32_t CONVERSION_RATE_HZ = 10'000;
static_assert(CONVERSION_RATE_HZ >= TARGET_RATE_HZ, "1x averaging cannot convert at TARGET_RATE_HZ");

// Time from a trigger until the results hold the new set for 3 axes at 1x averaging
// tmeasure is 50 us plus 25 us per extra axis (see datasheet section 6.5).
//   optionally add 10 us to start a conversion in active mode (see Table 7-3),
//   or 35 us to start a conversion in standby mode (trigger mode).
constexpr uint32_t CONVERSION_TIME_US = 120;

// Long enough for any triggered conversion to have finished
constexpr uint32_t SETTLE_US = 1000;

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

static uint32_t us_to_cycles(uint32_t us) { return (uint32_t)((uint64_t)us * F_CPU_ACTUAL / 1'000'000); }

static Sensor<Revision> default_configuration(TriggerMode trigger_mode) {
  Sensor<Revision> config = {
    .magnetic_channels    = TMAG5170::MagneticChannels::XYZ,
    .x_range              = RANGE,
    .y_range              = RANGE,
    .z_range              = RANGE,
    .trigger_mode         = trigger_mode,
    .conversion_averaging = TMAG5170::ConversionAveraging::X1,
    .operating_mode       = TMAG5170::OperatingMode::ACTIVE_TRIGGER,
  };
  return config;
}

// Initialise every sensor into `drivers` (indexed like BOARD::SENSORS)
static void require_all_initialized(Sensor<Revision> drivers[BOARD::NUM_SENSORS], TriggerMode trigger_mode) {
  for (uint8_t i = 0; i < BOARD::NUM_SENSORS; ++i) {
    drivers[i]          = default_configuration(trigger_mode);
    const Status status = TMAG5170::init_sensor(&drivers[i], BOARD::SENSORS[i].cs_pin);

    char message[48];
    snprintf(message, sizeof(message), "init %s: %s", BOARD::SENSORS[i].ref, TMAG5170::status_name(status));
    TEST_ASSERT_EQUAL_MESSAGE(Status::OK, status, message);
  }
}

// Read every sensor once, recording the cycle count at the end of each read.
// Returns the number of failed reads. A failed read leaves its reading unchanged.
static uint8_t read_all(
  const Sensor<Revision> drivers[BOARD::NUM_SENSORS],
  Reading                readings[BOARD::NUM_SENSORS],
  uint32_t               end_cycles[BOARD::NUM_SENSORS]
) {
  uint8_t failed = 0;

  for (uint8_t i = 0; i < BOARD::NUM_SENSORS; ++i) {
    if (TMAG5170::get_magfield_mT(&drivers[i], &readings[i]) != Status::OK) {
      ++failed;
    }
    end_cycles[i] = ARM_DWT_CYCCNT;
  }
  return failed;
}

// Conversion sets between two readings of one sensor. SET_COUNT is 3 bits, so this is only exact for fewer
// than 8 sets, which holds for reads one period apart.
static uint8_t sets_between(const Reading &before, const Reading &after) {
  return (uint8_t)((after.set_count - before.set_count) & 0x07);
}

// Reads that were not exactly one conversion newer than the previous read of the same sensor
struct Freshness {
  uint32_t stale;   // no new conversion: the same set read twice
  uint32_t skipped; // more than one new conversion: a set was never read
};

static void add_freshness(
  Freshness    *freshness,
  const Reading previous[BOARD::NUM_SENSORS],
  const Reading current[BOARD::NUM_SENSORS]
) {
  for (uint8_t i = 0; i < BOARD::NUM_SENSORS; ++i) {
    const uint8_t sets = sets_between(previous[i], current[i]);
    if (sets == 0) {
      ++freshness->stale;
    } else if (sets > 1) {
      ++freshness->skipped;
    }
  }
}

static void print_freshness(const Freshness &freshness) {
  char message[64];
  snprintf(message, sizeof(message), "stale reads %lu, skipped sets %lu", freshness.stale, freshness.skipped);
  TEST_MESSAGE(message);
}


/* Tests ---------------------------------------------------------------*/

// Time of one sensor read (3 SPI frames). Reads are one period apart, so each conversion has finished
// before the next read. If these were run back to back, a conversion could finish mid-read (MIXED_CONVERSIONS).
static void test_read_one_sensor(void) {
  Sensor<Revision> drivers[BOARD::NUM_SENSORS];
  require_all_initialized(drivers, TriggerMode::SPI);

  const Sensor<Revision> &driver = drivers[BOARD::Sensor_Position::CENTRE];
  TimeStats               stats  = empty_time_stats();

  for (uint16_t n = 0; n < NUM_READS; ++n) {
    Reading reading;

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
  require_all_initialized(drivers, TriggerMode::SPI);

  Reading   readings[BOARD::NUM_SENSORS];
  uint32_t  end_cycles[BOARD::NUM_SENSORS];
  TimeStats stats  = empty_time_stats();
  uint32_t  failed = 0;

  for (uint16_t n = 0; n < NUM_READS; ++n) {
    delayMicroseconds(PERIOD_US);
    const uint32_t start = ARM_DWT_CYCCNT;
    failed += read_all(drivers, readings, end_cycles);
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

// Read all sensors every period with SPI triggers, as a control loop would. Each read triggers that sensor's
// next conversion, so every read must be exactly one set newer than the last. The sensors are triggered one
// after another, so they sample at different times: the skew from the first to the last is reported.
static void test_fixed_rate_loop(void) {
  Sensor<Revision> drivers[BOARD::NUM_SENSORS];
  require_all_initialized(drivers, TriggerMode::SPI);

  Reading  previous[BOARD::NUM_SENSORS], current[BOARD::NUM_SENSORS];
  uint32_t end_cycles[BOARD::NUM_SENSORS];
  uint32_t failed = read_all(drivers, previous, end_cycles); // also triggers the first period's conversions

  const uint32_t period_cycles = F_CPU_ACTUAL / TARGET_RATE_HZ;
  TimeStats      busy          = empty_time_stats();
  TimeStats      lateness      = empty_time_stats();
  TimeStats      skew          = empty_time_stats();
  Freshness      freshness     = {0, 0};
  uint32_t       overruns      = 0;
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
    failed += read_all(drivers, current, end_cycles);
    add_time(&busy, ARM_DWT_CYCCNT - start);

    // The trigger is the end of each sensor's read (CS rising after the Z frame)
    add_time(&skew, end_cycles[BOARD::NUM_SENSORS - 1] - end_cycles[0]);
    add_freshness(&freshness, previous, current);
    memcpy(previous, current, sizeof(previous));

    deadline += period_cycles;
    if ((int32_t)(ARM_DWT_CYCCNT - deadline) > 0) {
      ++overruns;
    }
  }

  print_time_stats("busy per period", busy);
  print_time_stats("start lateness", lateness);
  print_time_stats("sampling skew, first to last sensor", skew);
  print_freshness(freshness);

  char message[64];
  snprintf(message, sizeof(message), "worst-case load: %.0f %%", 100.0 * busy.max_cycles / period_cycles);
  TEST_MESSAGE(message);

  TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, failed, "failed reads");
  TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, freshness.stale, "stale reads");
  TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, freshness.skipped, "skipped conversion sets");
  TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, overruns, "periods that overran");
}

// One ALERT pulse must start exactly one conversion on every sensor, so all sensors sample at the same edge.
// Without a pulse no sensor may convert, which shows that the conversions come from the pulse.
static void test_alert_trigger_converts_every_sensor_once(void) {
  Sensor<Revision> drivers[BOARD::NUM_SENSORS];
  require_all_initialized(drivers, TriggerMode::ALERT);

  // Configuring the pin may glitch the line low, far shorter than tw_trigger but not guaranteed to be
  // ignored, so any conversion it started is given time to finish
  TMAG5170::init_alert(BOARD::ALERT_PIN);
  delayMicroseconds(SETTLE_US);
  TEST_ASSERT_EQUAL_MESSAGE(HIGH, digitalRead(BOARD::ALERT_PIN), "ALERT held low before any pulse");

  Reading  previous[BOARD::NUM_SENSORS];
  Reading  current[BOARD::NUM_SENSORS];
  uint32_t end_cycles[BOARD::NUM_SENSORS];
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(0, read_all(drivers, previous, end_cycles), "failed reads");

  delayMicroseconds(SETTLE_US);
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(0, read_all(drivers, current, end_cycles), "failed reads");
  for (uint8_t i = 0; i < BOARD::NUM_SENSORS; ++i) {
    char message[48];
    snprintf(message, sizeof(message), "%s converted without a trigger", BOARD::SENSORS[i].ref);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(0, sets_between(previous[i], current[i]), message);
  }

  for (uint16_t n = 0; n < NUM_READS; ++n) {
    memcpy(previous, current, sizeof(previous));

    TMAG5170::trigger_alert(BOARD::ALERT_PIN);
    delayMicroseconds(SETTLE_US);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(0, read_all(drivers, current, end_cycles), "failed reads");

    for (uint8_t i = 0; i < BOARD::NUM_SENSORS; ++i) {
      const uint8_t sets = sets_between(previous[i], current[i]);
      if (sets != 1) {
        char message[64];
        snprintf(message, sizeof(message), "%s: %u conversions from pulse %u", BOARD::SENSORS[i].ref, sets, n);
        TEST_FAIL_MESSAGE(message);
      }
    }
  }
}

// Every period: one ALERT pulse starts all sensors' conversions at the same edge, then all are read once
// the conversion has finished. Conversion and reads both have to fit in one period.
static void test_alert_synchronised_loop(void) {
  Sensor<Revision> drivers[BOARD::NUM_SENSORS];
  require_all_initialized(drivers, TriggerMode::ALERT);
  TMAG5170::init_alert(BOARD::ALERT_PIN);
  delayMicroseconds(SETTLE_US); // see test_alert_trigger_converts_every_sensor_once

  Reading  previous[BOARD::NUM_SENSORS], current[BOARD::NUM_SENSORS];
  uint32_t end_cycles[BOARD::NUM_SENSORS];
  uint32_t failed = read_all(drivers, previous, end_cycles);

  const uint32_t period_cycles     = F_CPU_ACTUAL / TARGET_RATE_HZ;
  const uint32_t conversion_cycles = us_to_cycles(CONVERSION_TIME_US);
  TimeStats      busy              = empty_time_stats();
  TimeStats      lateness          = empty_time_stats();
  Freshness      freshness         = {0, 0};
  uint32_t       overruns          = 0;
  uint32_t       deadline          = ARM_DWT_CYCCNT + period_cycles;

  for (uint32_t n = 0; n < NUM_PERIODS; ++n) {
    // Wrap-safe busy-waits, as in test_fixed_rate_loop
    while ((int32_t)(ARM_DWT_CYCCNT - deadline) < 0) {
    }

    const uint32_t start = ARM_DWT_CYCCNT;
    add_time(&lateness, start - deadline);

    TMAG5170::trigger_alert(BOARD::ALERT_PIN);
    const uint32_t converted = ARM_DWT_CYCCNT + conversion_cycles;
    while ((int32_t)(ARM_DWT_CYCCNT - converted) < 0) {
    }

    failed += read_all(drivers, current, end_cycles);
    add_time(&busy, ARM_DWT_CYCCNT - start);

    add_freshness(&freshness, previous, current);
    memcpy(previous, current, sizeof(previous));

    deadline += period_cycles;
    if ((int32_t)(ARM_DWT_CYCCNT - deadline) > 0) {
      ++overruns;
    }
  }

  print_time_stats("busy per period (pulse, conversion, reads)", busy);
  print_time_stats("start lateness", lateness);
  print_freshness(freshness);

  char message[64];
  snprintf(message, sizeof(message), "worst-case load: %.0f %%", 100.0 * busy.max_cycles / period_cycles);
  TEST_MESSAGE(message);

  TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, failed, "failed reads");
  TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, freshness.stale, "stale reads");
  TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, freshness.skipped, "skipped conversion sets");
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
  RUN_TEST(test_alert_trigger_converts_every_sensor_once);
  RUN_TEST(test_alert_synchronised_loop);

  UNITY_END();
}

void loop() {}
