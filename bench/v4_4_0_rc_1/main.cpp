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

struct Benchmark {
  const char *name;
  void (*run)(void);
};

constexpr Benchmark BENCHMARKS[] = {
  {"read_time", bench_read_time},
};


/* Commands ------------------------------------------------------------*/

static void command_info(void) {
  Serial.printf("# info protocol=%u\n", PROTOCOL_VERSION);
  Serial.printf("# info board=%s\n", BOARD::NAME);
  Serial.printf("# info env=%s\n", BENCH_ENV);
  Serial.printf("# info commit=%s\n", BENCH_COMMIT);
  Serial.printf("# info dirty=%s\n", BENCH_DIRTY ? "true" : "false");
  Serial.printf("# info cpu_hz=%lu\n", F_CPU_ACTUAL);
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
