/*
 * Benchmark firmware for board 4.4.0-rc.1
 *
 * Waits for commands from the host, one per line, and replies in the format described in bench/README.md.
 */

/* Includes ------------------------------------------------------------*/
#include "INA214.h"
#include "TMAG5170.h"
#include "TMAG5170_Registers.h"
#include "boards/board_v4_4_0_rc_1.h"

#include <Arduino.h>
#include <string.h>

#if !defined(BENCH_COMMIT) || !defined(BENCH_DIRTY) || !defined(BENCH_ENV)
#error "Build with a bench_* environment, whose bench/stamp_commit.py records the commit"
#endif

namespace BOARD = BOARD_V4_4_0_RC_1;


/* Settings ------------------------------------------------------------*/

template <typename T> using MagSensor = TMAG5170::Sensor<T>;
using MagReading                      = TMAG5170::Reading;
using MagStatus                       = TMAG5170::Status;
using MagTriggerMode                  = TMAG5170::TriggerMode;

using MagRevision = BOARD::SensorRevision;
using MagRange    = MagRevision::Range;

// Version of the command and reply format in bench/README.md
constexpr uint8_t PROTOCOL_VERSION = 1;

// Longest command accepted [characters]
constexpr size_t MAX_COMMAND_LENGTH = 63;

constexpr MagRange                      RANGE     = MagRange::PM_75mT;
constexpr TMAG5170::ConversionAveraging AVERAGING = TMAG5170::ConversionAveraging::X1;


/* Helpers -------------------------------------------------------------*/

static double cycles_to_us(uint32_t cycles) { return cycles * 1e6 / F_CPU_ACTUAL; }

static uint32_t us_to_cycles(uint32_t us) { return (uint32_t)((uint64_t)us * F_CPU_ACTUAL / 1'000'000); }

// Initialise every sensor
static bool init_all(MagSensor<MagRevision> drivers[BOARD::NUM_MAG_SENSORS], MagTriggerMode trigger_mode) {
  for (uint8_t i = 0; i < BOARD::NUM_MAG_SENSORS; ++i) {
    drivers[i] = {
      .magnetic_channels    = TMAG5170::MagneticChannels::XYZ,
      .x_range              = RANGE,
      .y_range              = RANGE,
      .z_range              = RANGE,
      .trigger_mode         = trigger_mode,
      .conversion_averaging = AVERAGING,
      .operating_mode       = TMAG5170::OperatingMode::ACTIVE_TRIGGER,
    };

    const MagStatus status = TMAG5170::init_sensor(&drivers[i], BOARD::SENSORS[i].cs_pin);
    if (status != MagStatus::OK) {
      Serial.printf("# error init %s: %s\n", BOARD::SENSORS[i].ref, TMAG5170::status_name(status));
      return false;
    }
  }
  return true;
}

// Initialise every current sensor
static void init_currents(INA214::Sensor drivers[BOARD::NUM_SOLENOIDS]) {
  for (uint8_t i = 0; i < BOARD::NUM_SOLENOIDS; ++i) {
    drivers[i] = {.shunt_ohm = BOARD::CURRENT_SHUNT_OHM, .reference_V = BOARD::CURRENT_REFERENCE_V};
    INA214::init_sensor(&drivers[i], BOARD::CURRENT_SENSORS[i].pin);
  }
}

// Common settings shared by each benchmark
static void print_sensor_params(void) {
  Serial.printf("# param spi_clock_hz=%lu\n", TMAG5170::SPI_CLOCK_HZ);
  Serial.printf("# param range_mT=%.0f\n", TMAG5170::full_scale_mT(RANGE));
  Serial.printf("# param averaging=%u\n", 1u << (uint8_t)AVERAGING); // CONV_AVG code n averages 2^n samples
}


/* Benchmarks ----------------------------------------------------------*/

// Iterations of the read-time benchmark, each reading every sensor once
constexpr uint16_t READ_TIME_ITERATIONS = 100;

// Pause before each iteration. Longer than a conversion (about 110 us at 1x averaging, datasheet section 6.5),
// so the conversion a read triggers has finished before that sensor is read again: a read during a conversion
// may return MIXED_CONVERSIONS.
constexpr uint32_t READ_TIME_PAUSE_US = 200;

struct Read_Time {
  uint32_t  start_cycles; // from the start of the run
  uint32_t  end_cycles;
  MagStatus status;
};

// Time of each sensor read: 3 SPI frames, their CRC checks and the conversion to mT. The sensors are read in
// turn, and every iteration starts with a pause, so this times the bus rather than waiting for conversions.
// Times are 32-bit cycle counts from the start of the run, so a run must be shorter than 2^32 cycles (about
// 7 s at 600 MHz); this one takes about 0.3 s.
static void bench_read_time(void) {
  MagSensor<MagRevision> drivers[BOARD::NUM_MAG_SENSORS];
  if (!init_all(drivers, MagTriggerMode::SPI)) {
    return;
  }

  Read_Time      reads[READ_TIME_ITERATIONS][BOARD::NUM_MAG_SENSORS];
  const uint32_t run_start = ARM_DWT_CYCCNT;

  for (uint16_t n = 0; n < READ_TIME_ITERATIONS; ++n) {
    delayMicroseconds(READ_TIME_PAUSE_US);

    for (uint8_t i = 0; i < BOARD::NUM_MAG_SENSORS; ++i) {
      MagReading reading;
      reads[n][i].start_cycles = ARM_DWT_CYCCNT - run_start;
      reads[n][i].status       = TMAG5170::get_magfield_mT(&drivers[i], &reading);
      reads[n][i].end_cycles   = ARM_DWT_CYCCNT - run_start;
    }
  }

  Serial.printf("# param iterations=%u\n", READ_TIME_ITERATIONS);
  Serial.printf("# param pause_us=%lu\n", READ_TIME_PAUSE_US);
  Serial.println("# param trigger=spi");
  print_sensor_params();

  Serial.println("# table reads");
  Serial.println("iteration,sensor,t_read_start_us,t_read_end_us,status");
  for (uint16_t n = 0; n < READ_TIME_ITERATIONS; ++n) {
    for (uint8_t i = 0; i < BOARD::NUM_MAG_SENSORS; ++i) {
      Serial.printf(
        "%u,%s,%.3f,%.3f,%s\n",
        n,
        BOARD::SENSORS[i].ref,
        cycles_to_us(reads[n][i].start_cycles),
        cycles_to_us(reads[n][i].end_cycles),
        TMAG5170::status_name(reads[n][i].status)
      );
    }
  }
  Serial.println("# end");
  Serial.println("# done");
}

// How the magnetic sensors are sampled in every period of the control loop
enum class Sampling : uint8_t {
  SPI_TRIGGER,            // Read every sensor. Each read starts the next conversion of the sensor it reads
  ALERT_TRIGGER,          // Read every sensor, then start the next conversion of them all with one ALERT pulse
  BLOCKING_ALERT_TRIGGER, // Start a conversion of them all with one ALERT pulse, wait for it, then read every sensor
  BLOCKING_ALERT_TRIGGER_CURRENTS_FIRST, // As BLOCKING_ALERT_TRIGGER, but read the currents during the conversion
};

constexpr uint32_t LOOP_RATE_HZ             = 2500;
constexpr uint16_t SAMPLE_TIMING_ITERATIONS = 100;

// How many iterations to use the estimate the conversion time
// This should be done before running the actual sample timing
constexpr uint16_t CONVERSION_ITERATIONS = 20;

// How much of an extra buffer to add to conversion timing blocking waits
constexpr uint32_t CONVERSION_MARGIN_US = 2;

// A ceiling on how long a conversion should take
constexpr uint32_t CONVERSION_MAX_TIME = 1000;

// Note that cycle counts may wrap!
// The Teensy cycle counter is 32 bit, and at 600 MHz it will overflow after 7.15s

struct Conversion_Time {
  uint32_t running_cycles;  // Cycle count for the last poll that found the conversion running
                            // relative to the cycle count when the conversion was triggered
  uint32_t finished_cycles; // Cycle count for the first poll that found the conversion finished
                            // relative to the cycle count when the conversion was triggered
};

struct Magnetic_Read {
  uint32_t  start_cycles;   // Cycle count when the SPI read was started
  uint32_t  end_cycles;     // Cycle count when the SPI read finished
  uint32_t  trigger_cycles; // Cycle count when the ALERT trigger was issued, in the same period as start/end
  uint8_t   set_count;      // SET_COUNT returned by the SPI read
  MagStatus status;
};

struct Current_Read {
  uint32_t start_cycles; // Cycle count when the SPI reading was started
  uint32_t end_cycles;   // Cycle count when the SPI reading was completed
  double   current_A;
};

// Read the `SET_COUNT` for the last conversion the sensor has finished
static MagStatus read_set_count(const MagSensor<MagRevision> *driver, uint8_t *set_count) {
  uint16_t        conv_status;
  const MagStatus status =
    TMAG5170::read_register(driver->cs_pin, TMAG5170::CONV_STATUS::ADDRESS, &conv_status, TMAG5170_CMD_NONE);

  if (status == MagStatus::OK) {
    *set_count = (uint8_t)TMAG5170::get_field(TMAG5170::CONV_STATUS::SET_COUNT, conv_status);
  }
  return status;
}

// Estimate the time for one conversion by polling until the `SET_COUNT` has changed.
// Note that the conversion finishes somewhere between the last two polls, which are one SPI frame (about 5 us) apart.
// An attempt at compensating for this is implemented, by offsetting the polling by a fraction of a us for each
// iteration. Returns false if a frame fails, or no conversion finishes within a reasonable amount of time.
static bool
time_conversion(const MagSensor<MagRevision> *driver, Sampling sampling, uint16_t iteration, Conversion_Time *time) {
  uint8_t before;

  // Ensure that any previous conversion has completed
  delayMicroseconds(CONVERSION_MAX_TIME);

  // Read `SET_COUNT`, and calculate time required for a single poll
  const uint32_t poll_start = ARM_DWT_CYCCNT;
  if (read_set_count(driver, &before) != MagStatus::OK) {
    return false;
  }
  const uint32_t poll_cycles = ARM_DWT_CYCCNT - poll_start;

  // Start a new conversion
  if (sampling == Sampling::SPI_TRIGGER) {
    MagReading reading;
    if (TMAG5170::get_magfield_mT(driver, &reading) != MagStatus::OK) {
      return false;
    }
  } else {
    TMAG5170::trigger_alert(BOARD::ALERT_PIN);
  }
  const uint32_t trigger    = ARM_DWT_CYCCNT;
  const uint32_t timeout    = us_to_cycles(CONVERSION_MAX_TIME);
  const uint32_t first_poll = poll_cycles * iteration / CONVERSION_ITERATIONS;

  // Start polling a little later every iteration
  while (ARM_DWT_CYCCNT - trigger < first_poll) {
  }

  // Timing sequence
  uint32_t running = 0;
  uint32_t poll;
  do {
    uint8_t set_count;

    poll = ARM_DWT_CYCCNT - trigger;
    if (read_set_count(driver, &set_count) != MagStatus::OK) {
      return false;
    }
    if (set_count != before) {
      *time = {running, poll};
      return true;
    }
    running = poll;
  } while (poll < timeout);

  return false;
}

// Read every current sensor, and record when each read started and ended
static void read_currents(
  const INA214::Sensor drivers[BOARD::NUM_SOLENOIDS],
  Current_Read         reads[BOARD::NUM_SOLENOIDS],
  uint32_t             run_start
) {
  for (uint8_t i = 0; i < BOARD::NUM_SOLENOIDS; ++i) {
    reads[i].start_cycles = ARM_DWT_CYCCNT - run_start;
    reads[i].current_A    = INA214::get_current_A(&drivers[i]);
    reads[i].end_cycles   = ARM_DWT_CYCCNT - run_start;
  }
}

// Benchmark recording the relative timing of magnetic fields and currents, each period in a loop.
// Records when each read started and ended and when the conversions were triggered.
// The solenoid drivers are left alone.
// Note that the timings for the conversions are inferred based on an initial calibration rather than timed each
// iteration ran, as polling for its end would keep the bus busy while the currents are read. Times are 32-bit cycle
// counts from the start of the first period.
// Period n starts n / LOOP_RATE_HZ later.
static void bench_sample_timing(Sampling sampling) {
  const MagTriggerMode trigger_mode   = sampling == Sampling::SPI_TRIGGER ? MagTriggerMode::SPI : MagTriggerMode::ALERT;
  const bool           currents_first = sampling == Sampling::BLOCKING_ALERT_TRIGGER_CURRENTS_FIRST;
  const bool           blocking       = sampling == Sampling::BLOCKING_ALERT_TRIGGER || currents_first;

  MagSensor<MagRevision> drivers[BOARD::NUM_MAG_SENSORS];
  if (!init_all(drivers, trigger_mode)) {
    return;
  }
  if (trigger_mode == MagTriggerMode::ALERT) {
    TMAG5170::init_alert(BOARD::ALERT_PIN);
  }

  INA214::Sensor current_drivers[BOARD::NUM_SOLENOIDS];
  init_currents(current_drivers);

  // Estimate the longest conversion time
  Conversion_Time conversions[CONVERSION_ITERATIONS][BOARD::NUM_MAG_SENSORS];
  for (uint16_t n = 0; n < CONVERSION_ITERATIONS; ++n) {
    for (uint8_t i = 0; i < BOARD::NUM_MAG_SENSORS; ++i) {
      if (!time_conversion(&drivers[i], sampling, n, &conversions[n][i])) {
        Serial.printf("# error %s: no conversion timed within %lu us\n", BOARD::SENSORS[i].ref, CONVERSION_MAX_TIME);
        return;
      }
    }
  }
  uint32_t longest_cycles = 0;
  for (uint16_t n = 0; n < CONVERSION_ITERATIONS; ++n) {
    for (uint8_t i = 0; i < BOARD::NUM_MAG_SENSORS; ++i) {
      longest_cycles = max(longest_cycles, conversions[n][i].finished_cycles);
    }
  }

  Magnetic_Read  magnetic[SAMPLE_TIMING_ITERATIONS][BOARD::NUM_MAG_SENSORS];
  Current_Read   currents[SAMPLE_TIMING_ITERATIONS][BOARD::NUM_SOLENOIDS];
  const uint32_t period_cycles = F_CPU_ACTUAL / LOOP_RATE_HZ;
  const uint32_t wait_cycles   = longest_cycles + us_to_cycles(CONVERSION_MARGIN_US);
  const uint32_t run_start     = ARM_DWT_CYCCNT + period_cycles;

  for (uint16_t n = 0; n < SAMPLE_TIMING_ITERATIONS; ++n) {
    // Busy-wait for the start of the period.
    // Differences of cycle counts stay correct when the 32-bit counter wraps
    const uint32_t period_start = run_start + n * period_cycles;
    while ((int32_t)(ARM_DWT_CYCCNT - period_start) < 0) {
    }

    // Trigger ALERT and record the time the pulse finishes
    uint32_t alert = 0; // end of the ALERT pulse
    if (blocking) {
      TMAG5170::trigger_alert(BOARD::ALERT_PIN);
      alert = ARM_DWT_CYCCNT;
      if (currents_first) {
        read_currents(current_drivers, currents[n], run_start);
      }
      while (ARM_DWT_CYCCNT - alert < wait_cycles) {
      }
    }

    // Read magnetic sensors and record the time they finish
    for (uint8_t i = 0; i < BOARD::NUM_MAG_SENSORS; ++i) {
      MagReading reading          = {};
      magnetic[n][i].start_cycles = ARM_DWT_CYCCNT - run_start;
      magnetic[n][i].status       = TMAG5170::get_magfield_mT(&drivers[i], &reading);
      magnetic[n][i].end_cycles   = ARM_DWT_CYCCNT - run_start;
      magnetic[n][i].set_count    = reading.set_count;
    }

    // In ALERT_TRIGGER sampling mode, pulse the ALERT line immediately after reading the magnetic sensors
    if (sampling == Sampling::ALERT_TRIGGER) {
      TMAG5170::trigger_alert(BOARD::ALERT_PIN);
      alert = ARM_DWT_CYCCNT;
    }

    // Read and record times for current sampling (except in modes which require current sampling to happen before field
    // readout)
    if (!currents_first) {
      read_currents(current_drivers, currents[n], run_start);
    }

    // Record the times at which the conversion was started.
    for (uint8_t i = 0; i < BOARD::NUM_MAG_SENSORS; ++i) {
      magnetic[n][i].trigger_cycles = sampling == Sampling::SPI_TRIGGER ? magnetic[n][i].end_cycles : alert - run_start;
    }
  }

  // Output results over serial
  Serial.printf("# param iterations=%u\n", SAMPLE_TIMING_ITERATIONS);
  Serial.printf("# param rate_hz=%lu\n", LOOP_RATE_HZ);
  Serial.printf("# param trigger=%s\n", trigger_mode == MagTriggerMode::SPI ? "spi" : "alert");
  if (blocking) {
    Serial.printf("# param conversion_margin_us=%lu\n", CONVERSION_MARGIN_US);
    Serial.printf("# param conversion_wait_us=%.3f\n", cycles_to_us(wait_cycles));
  }
  print_sensor_params();
  Serial.printf("# param adc_resolution_bits=%u\n", INA214::ADC_RESOLUTION_BITS);
  Serial.printf("# param adc_averaging=%u\n", INA214::ADC_AVERAGING);

  Serial.println("# table conversions");
  Serial.println("iteration,sensor,t_running_us,t_finished_us");
  for (uint16_t n = 0; n < CONVERSION_ITERATIONS; ++n) {
    for (uint8_t i = 0; i < BOARD::NUM_MAG_SENSORS; ++i) {
      Serial.printf(
        "%u,%s,%.3f,%.3f\n",
        n,
        BOARD::SENSORS[i].ref,
        cycles_to_us(conversions[n][i].running_cycles),
        cycles_to_us(conversions[n][i].finished_cycles)
      );
    }
  }
  Serial.println("# end");

  Serial.println("# table magnetic");
  Serial.println("iteration,sensor,t_read_start_us,t_read_end_us,t_trigger_us,set_count,status");
  for (uint16_t n = 0; n < SAMPLE_TIMING_ITERATIONS; ++n) {
    for (uint8_t i = 0; i < BOARD::NUM_MAG_SENSORS; ++i) {
      Serial.printf(
        "%u,%s,%.3f,%.3f,%.3f,%u,%s\n",
        n,
        BOARD::SENSORS[i].ref,
        cycles_to_us(magnetic[n][i].start_cycles),
        cycles_to_us(magnetic[n][i].end_cycles),
        cycles_to_us(magnetic[n][i].trigger_cycles),
        magnetic[n][i].set_count,
        TMAG5170::status_name(magnetic[n][i].status)
      );
    }
  }
  Serial.println("# end");

  Serial.println("# table currents");
  Serial.println("iteration,sensor,t_read_start_us,t_read_end_us,current_A");
  for (uint16_t n = 0; n < SAMPLE_TIMING_ITERATIONS; ++n) {
    for (uint8_t i = 0; i < BOARD::NUM_SOLENOIDS; ++i) {
      Serial.printf(
        "%u,%s,%.3f,%.3f,%.4f\n",
        n,
        BOARD::CURRENT_SENSORS[i].ref,
        cycles_to_us(currents[n][i].start_cycles),
        cycles_to_us(currents[n][i].end_cycles),
        currents[n][i].current_A
      );
    }
  }
  Serial.println("# end");
  Serial.println("# done");
}

static void bench_sample_timing_spi(void) { bench_sample_timing(Sampling::SPI_TRIGGER); }
static void bench_sample_timing_alert(void) { bench_sample_timing(Sampling::ALERT_TRIGGER); }
static void bench_sample_timing_blocking(void) { bench_sample_timing(Sampling::BLOCKING_ALERT_TRIGGER); }
static void bench_sample_timing_blocking_currents_first(void) {
  bench_sample_timing(Sampling::BLOCKING_ALERT_TRIGGER_CURRENTS_FIRST);
}

struct Benchmark {
  const char *name;
  void (*run)(void);
};

constexpr Benchmark BENCHMARKS[] = {
  {"read_time",                             bench_read_time                            },
  {"sample_timing_spi",                     bench_sample_timing_spi                    },
  {"sample_timing_alert",                   bench_sample_timing_alert                  },
  {"sample_timing_blocking",                bench_sample_timing_blocking               },
  {"sample_timing_blocking_currents_first", bench_sample_timing_blocking_currents_first},
};


/* Commands ------------------------------------------------------------*/

static void command_info(void) {
  Serial.printf("# info protocol=%u\n", PROTOCOL_VERSION);
  Serial.printf("# info board=%s\n", BOARD::NAME);
  Serial.printf("# info env=%s\n", BENCH_ENV);
  Serial.printf("# info commit=%s\n", BENCH_COMMIT);
  Serial.printf("# info dirty=%s\n", BENCH_DIRTY ? "true" : "false");
  Serial.printf("# info cpu_hz=%lu\n", F_CPU_ACTUAL);

  const char *separator = "";
  Serial.print("# info benchmarks=");
  for (const Benchmark &benchmark : BENCHMARKS) {
    Serial.printf("%s%s", separator, benchmark.name);
    separator = ",";
  }
  Serial.println();
  Serial.println("# done");
}

static void command_run(const char *name) {
  for (const Benchmark &benchmark : BENCHMARKS) {
    if (strcmp(name, benchmark.name) == 0) {
      benchmark.run();
      return;
    }
  }
  Serial.printf("# error unknown benchmark: %s\n", name);
}

static void run_command(const char *command) {
  if (strcmp(command, "info") == 0) {
    command_info();
  } else if (strncmp(command, "run ", 4) == 0) {
    command_run(command + 4);
  } else {
    Serial.printf("# error unknown command: %s\n", command);
  }
}


/* Main ----------------------------------------------------------------*/

void setup() {
  char   command[MAX_COMMAND_LENGTH + 1];
  size_t length   = 0;
  bool   too_long = false;

  while (true) {
    if (Serial.available() == 0) {
      continue;
    }

    const int c = Serial.read();
    if (c == '\r') {
      continue;
    }
    if (c != '\n') {
      if (length < MAX_COMMAND_LENGTH) {
        command[length++] = (char)c;
      } else {
        too_long = true;
      }
      continue;
    }

    command[length] = '\0';
    if (too_long) {
      Serial.printf("# error command longer than %u characters\n", MAX_COMMAND_LENGTH);
    } else if (length > 0) {
      run_command(command);
    }
    length   = 0;
    too_long = false;
  }
}

void loop() {}
