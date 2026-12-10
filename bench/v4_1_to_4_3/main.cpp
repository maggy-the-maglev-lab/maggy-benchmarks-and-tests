/*
 * Benchmark firmware for boards 4.1-4.3
 *
 * Waits for commands from the host, one per line, and replies in the format described in bench/README.md.
 */

/* Includes ------------------------------------------------------------*/
#include "INA214.h"
#include "TLV493D.h"

#include <Arduino.h>
#include <Wire.h>
#include <string.h>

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

#if !defined(BENCH_COMMIT) || !defined(BENCH_DIRTY) || !defined(BENCH_ENV)
#error "Build with a bench_* environment, whose bench/stamp_commit.py records the commit"
#endif

#ifndef MAG_SENSOR_TLV493D_A1B6
#error "The benchmarks only support the TLV493D-A1B6 so far"
#endif

namespace Mag = BOARD::MagDriver;

static_assert(!BOARD::USES_MUX, "The benchmarks do not select mux channels yet");


/* Settings ------------------------------------------------------------*/

using MagReading = Mag::Reading;
using MagStatus  = Mag::Status;

constexpr uint8_t PROTOCOL_VERSION = 1;

// Longest command accepted [characters]
constexpr size_t MAX_COMMAND_LENGTH = 63;

// Without the I2C switch, the centre sensor is the only one on the bus
constexpr const char *SENSOR = BOARD::SENSORS[BOARD::CENTRE].ref;


/* Helpers -------------------------------------------------------------*/

static double cycles_to_us(uint32_t cycles) { return cycles * 1e6 / F_CPU_ACTUAL; }

static uint32_t us_to_cycles(uint32_t us) { return (uint32_t)((uint64_t)us * F_CPU_ACTUAL / 1'000'000); }

// Initialise the sensor in master controlled mode, where each read starts the next measurement
static bool init_magsensor(const Mag::TemperatureMeasurement enable_temperature) {
  const Mag::Sensor config = {
    .power_mode              = Mag::PowerMode::MASTER_CONTROLLED,
    .temperature_measurement = enable_temperature,
  };

  const MagStatus status = Mag::init_sensor(&config);
  if (status != MagStatus::OK) {
    Serial.printf("# error init %s: %s\n", SENSOR, Mag::status_name(status));
    return false;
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
static void print_sensor_params(const Mag::TemperatureMeasurement enable_temperature) {
  Serial.printf("# param i2c_clock_hz=%lu\n", Mag::I2C_CLOCK_HZ);
  Serial.printf(
    "# param measure_temperature=%s\n",
    enable_temperature == Mag::TemperatureMeasurement::ENABLED ? "true" : "false"
  );
}


/* Benchmarks ----------------------------------------------------------*/

// Iterations of the read-time benchmark
constexpr uint16_t READ_TIME_ITERATIONS = 100;

// Pause before each read, needs to be longer than a conversion
constexpr uint32_t READ_TIME_PAUSE_US = 500;

struct ReadTime {
  uint32_t  start_cycles; // from the start of the run
  uint32_t  end_cycles;
  MagStatus status;
};

// Time of each sensor read, consisting of 7 bytes over I2C and the conversion to mT.
// This only times the bus, and does not include waiting for measurements.
// Times are 32-bit cycle counts from the start of the run, so a run must be shorter than 2^32 cycles (about
// 7 s at 600 MHz); this one takes about 60 ms.
static void bench_read_time(void) {
  if (!init_magsensor(Mag::TemperatureMeasurement::DISABLED)) {
    return;
  }

  ReadTime       reads[READ_TIME_ITERATIONS];
  const uint32_t run_start = ARM_DWT_CYCCNT;

  for (uint16_t n = 0; n < READ_TIME_ITERATIONS; ++n) {
    MagReading reading;

    delayMicroseconds(READ_TIME_PAUSE_US);
    reads[n].start_cycles = ARM_DWT_CYCCNT - run_start;
    reads[n].status       = Mag::get_magfield_mT(&reading);
    reads[n].end_cycles   = ARM_DWT_CYCCNT - run_start;
  }

  Serial.printf("# param iterations=%u\n", READ_TIME_ITERATIONS);
  Serial.printf("# param pause_us=%lu\n", READ_TIME_PAUSE_US);
  Serial.println("# param trigger=i2c");
  print_sensor_params(Mag::TemperatureMeasurement::DISABLED);

  Serial.println("# table reads");
  Serial.println("iteration,sensor,t_read_start_us,t_read_end_us,status");
  for (uint16_t n = 0; n < READ_TIME_ITERATIONS; ++n) {
    Serial.printf(
      "%u,%s,%.3f,%.3f,%s\n",
      n,
      SENSOR,
      cycles_to_us(reads[n].start_cycles),
      cycles_to_us(reads[n].end_cycles),
      Mag::status_name(reads[n].status)
    );
  }
  Serial.println("# end");
  Serial.println("# done");
}

constexpr uint32_t LOOP_RATE_HZ             = 2500;
constexpr uint16_t SAMPLE_TIMING_ITERATIONS = 100;

// How many measurements to time before the run, to estimate how long one takes
constexpr uint16_t CONVERSION_ITERATIONS = 100;

// A ceiling on how long a measurement should take
constexpr uint32_t CONVERSION_MAX_TIME = 1000; // us

// Bytes read when polling FRM and CH: registers 0H-3H, as both are in 3H.
// A measurement only starts once 6H has been read, polling should not start a new conversion
constexpr uint8_t POLL_LENGTH = Mag::TEMP::ADDRESS + 1;

// Bus clock while timing measurements. A read always starts at 0H, so the first poll after a trigger gets to 3H about
// 4 bytes later: about 90 us at 400 kHz, after Bx has finished, but about 40 us at 1 MHz.
// The measurement runs inside the sensor, so its timing does not depend on the clock.
constexpr uint32_t TIMING_I2C_CLOCK_HZ = 1'000'000;

// Pairs of reads timed to find the time of one byte on the bus
constexpr uint16_t BYTE_TIME_ITERATIONS = 20;

// Channels a measurement converts, in order: Bx, By, Bz and, when it is measured, the temperature
constexpr uint8_t     MAX_CHANNELS                = 4;
constexpr const char *CHANNEL_NAMES[MAX_CHANNELS] = {"bx", "by", "bz", "temperature"};

// Note that cycle counts may wrap!
// The Teensy cycle counter is 32 bit, and at 600 MHz it will overflow after 7.15s

// Polls bounding the end of a channel, in cycles from when the measurement was triggered
struct ChannelEnd {
  uint32_t running_cycles;  // Last poll that found the channel converting, 0 if none did
  uint32_t finished_cycles; // First poll that found it finished
};

struct ConversionTime {
  ChannelEnd channels[MAX_CHANNELS]; // The last channel converted ends with the measurement
};

// FRM and CH, as a poll found them
struct Poll {
  uint8_t frame_count; // FRM of the last measurement the sensor finished
  uint8_t channel;     // CH, the channel converting. It reads 0 both while Bx converts and once the measurement finished
};

struct MagneticRead {
  uint32_t  start_cycles; // Cycle count when the I2C read was started
  uint32_t  end_cycles;   // Cycle count when the I2C read finished, which also started the next measurement
  uint8_t   frame_count;  // FRM returned by the I2C read
  uint8_t   channel;      // CH returned by the I2C read: 0 if the measurement had finished, else the channel converting
  MagStatus status;
};

struct CurrentRead {
  uint32_t start_cycles; // Cycle count when the ADC reading was started
  uint32_t end_cycles;   // Cycle count when the ADC reading was completed
  double   current_A;
};

// Read the field (registers 0H-6H) like Mag::get_magfield_mT, which also starts the next measurement, and keep FRM
// and CH from 3H. Unlike get_magfield_mT, FRM and CH are kept when the read lands during a measurement
// (CONVERSION_RUNNING). The benchmark does not use the field, so it is not converted to mT.
static MagStatus read_magnetic(MagneticRead *read) {
  uint8_t         rx[Mag::MAGFIELD_READ_LENGTH];
  const MagStatus status = Mag::read_registers(rx, Mag::MAGFIELD_READ_LENGTH);

  if (status != MagStatus::OK) {
    return status;
  }
  read->frame_count = Mag::rx_frame_count(rx);
  read->channel     = Mag::get_field(Mag::TEMP::CH, rx[Mag::TEMP::ADDRESS]);
  return Mag::rx_measurement_finished(rx) ? MagStatus::OK : MagStatus::CONVERSION_RUNNING;
}

// Read FRM and CH (registers 0H-3H), without starting a measurement
static MagStatus poll_measurement(Poll *poll) {
  uint8_t         rx[POLL_LENGTH];
  const MagStatus status = Mag::read_registers(rx, POLL_LENGTH);

  if (status == MagStatus::OK) {
    poll->frame_count = Mag::get_field(Mag::TEMP::FRM, rx[Mag::TEMP::ADDRESS]);
    poll->channel     = Mag::get_field(Mag::TEMP::CH, rx[Mag::TEMP::ADDRESS]);
  }
  return status;
}

// Channels of the measurement that a poll found finished. Once FRM has changed, they all have. Until then, CH is the
// channel converting and the ones before it have finished, as CH reads 0 while Bx converts.
static uint8_t channels_finished(const Poll *poll, uint8_t frame_count_before, uint8_t num_channels) {
  if (poll->frame_count != frame_count_before) {
    return num_channels;
  }
  // The channel converting has not finished, even if CH were to name one past those measured
  return poll->channel < num_channels ? poll->channel : num_channels - 1;
}

// Time of one byte on the bus at the current clock [cycles]: the difference between a read (0H-6H) and a poll (0H-3H),
// divided by the 3 bytes the read is longer. Both have the same START, address byte and STOP.
// Returns false if a read fails.
static bool time_byte(uint32_t *byte_cycles) {
  uint8_t  rx[Mag::MAGFIELD_READ_LENGTH];
  uint32_t difference = 0;

  for (uint16_t n = 0; n < BYTE_TIME_ITERATIONS; ++n) {
    // Let the measurement started by the previous read finish
    delayMicroseconds(CONVERSION_MAX_TIME);

    const uint32_t poll_start = ARM_DWT_CYCCNT;
    if (Mag::read_registers(rx, POLL_LENGTH) != MagStatus::OK) {
      return false;
    }
    const uint32_t read_start = ARM_DWT_CYCCNT;
    if (Mag::read_registers(rx, Mag::MAGFIELD_READ_LENGTH) != MagStatus::OK) {
      return false;
    }
    const uint32_t read_end = ARM_DWT_CYCCNT;
    difference += (read_end - read_start) - (read_start - poll_start);
  }
  *byte_cycles = difference / BYTE_TIME_ITERATIONS / (Mag::MAGFIELD_READ_LENGTH - POLL_LENGTH);
  return true;
}

// Time when each channel of one measurement finishes, by polling FRM and CH until FRM has changed.
// FRM and CH are the last byte of a poll, so each poll is timed by when it ends. A channel finishes somewhere between
// the last poll that found it converting and the first that found it finished, one poll (5 bytes) apart. Starting to
// poll a little later every iteration steps the polls of all the iterations through that gap.
// Returns false if a read fails, or the measurement does not finish within CONVERSION_MAX_TIME.
static bool time_conversion(uint16_t iteration, uint8_t num_channels, ConversionTime *time) {
  Poll before;

  // Ensure that any previous measurement has completed
  delayMicroseconds(CONVERSION_MAX_TIME);

  // Read FRM, and calculate time required for a single poll
  const uint32_t poll_start = ARM_DWT_CYCCNT;
  if (poll_measurement(&before) != MagStatus::OK) {
    return false;
  }
  const uint32_t poll_cycles = ARM_DWT_CYCCNT - poll_start;

  // Start a new measurement with a read like those of the sample loop
  uint8_t rx[Mag::MAGFIELD_READ_LENGTH];
  if (Mag::read_registers(rx, Mag::MAGFIELD_READ_LENGTH) != MagStatus::OK) {
    return false;
  }
  const uint32_t trigger    = ARM_DWT_CYCCNT;
  const uint32_t timeout    = us_to_cycles(CONVERSION_MAX_TIME);
  const uint32_t first_poll = poll_cycles * iteration / CONVERSION_ITERATIONS;

  // Start polling a little later every iteration
  while (ARM_DWT_CYCCNT - trigger < first_poll) {
  }

  // Timing sequence
  uint8_t  reached  = 0; // channels found finished so far
  uint32_t previous = 0; // previous poll, 0 before the first
  uint32_t poll;
  do {
    Poll current;

    if (poll_measurement(&current) != MagStatus::OK) {
      return false;
    }
    poll = ARM_DWT_CYCCNT - trigger;

    // A poll may find several channels finished, if they were shorter than a poll
    const uint8_t finished = channels_finished(&current, before.frame_count, num_channels);
    for (; reached < finished; ++reached) {
      time->channels[reached] = {previous, poll};
    }
    if (reached == num_channels) {
      return true;
    }
    previous = poll;
  } while (poll < timeout);

  return false;
}

// Time the bus, then CONVERSION_ITERATIONS measurements with the bus at TIMING_I2C_CLOCK_HZ, and restore its clock.
// `byte_cycles` is the time of one byte at the clock of the run, `timing_byte_cycles` at TIMING_I2C_CLOCK_HZ.
// Returns false, after printing an error, if a read fails or a measurement does not finish.
static bool time_conversions(
  uint8_t        num_channels,
  ConversionTime conversions[CONVERSION_ITERATIONS],
  uint32_t      *byte_cycles,
  uint32_t      *timing_byte_cycles
) {
  if (!time_byte(byte_cycles)) {
    Serial.printf("# error %s: a read failed while timing the bus\n", SENSOR);
    return false;
  }

  TLV493D_I2C_PORT.setClock(TIMING_I2C_CLOCK_HZ);
  bool ok = time_byte(timing_byte_cycles);
  for (uint16_t n = 0; ok && n < CONVERSION_ITERATIONS; ++n) {
    ok = time_conversion(n, num_channels, &conversions[n]);
  }
  TLV493D_I2C_PORT.setClock(Mag::I2C_CLOCK_HZ);

  if (!ok) {
    Serial.printf(
      "# error %s: a read failed, or no measurement finished within %lu us, while timing measurements at %lu Hz\n",
      SENSOR,
      CONVERSION_MAX_TIME,
      TIMING_I2C_CLOCK_HZ
    );
  }
  return ok;
}

// Read every current sensor, and record when each read started and ended
static void read_currents(
  const INA214::Sensor drivers[BOARD::NUM_SOLENOIDS],
  CurrentRead          reads[BOARD::NUM_SOLENOIDS],
  uint32_t             run_start
) {
  for (uint8_t i = 0; i < BOARD::NUM_SOLENOIDS; ++i) {
    reads[i].start_cycles = ARM_DWT_CYCCNT - run_start;
    reads[i].current_A    = INA214::get_current_A(&drivers[i]);
    reads[i].end_cycles   = ARM_DWT_CYCCNT - run_start;
  }
}

// Relative timing of magnetic fields and currents, each period in a loop.
// Each read of the magnetic sensor starts its next measurement. The currents are read after it, or with
// `currents_first` before it, as the controller of the toolbox does.
// Note that the measurement time is estimated before the run rather than timed every period, as polling for its
// end would keep the bus busy. Times are 32-bit cycle counts from the start of the first period.
// Period n starts n / LOOP_RATE_HZ later.
static void bench_sample_timing_i2c(const Mag::TemperatureMeasurement enable_temperature, const bool currents_first) {
  if (!init_magsensor(enable_temperature)) {
    return;
  }

  INA214::Sensor current_drivers[BOARD::NUM_SOLENOIDS];
  init_currents(current_drivers);

  // Estimate when each channel of a measurement ends
  const uint8_t num_channels = enable_temperature == Mag::TemperatureMeasurement::ENABLED ? 4 : 3;
  ConversionTime conversions[CONVERSION_ITERATIONS];
  uint32_t       byte_cycles;
  uint32_t       timing_byte_cycles;
  if (!time_conversions(num_channels, conversions, &byte_cycles, &timing_byte_cycles)) {
    return;
  }

  MagneticRead   magnetic[SAMPLE_TIMING_ITERATIONS] = {};
  CurrentRead    currents[SAMPLE_TIMING_ITERATIONS][BOARD::NUM_SOLENOIDS];
  const uint32_t period_cycles = F_CPU_ACTUAL / LOOP_RATE_HZ;
  const uint32_t run_start     = ARM_DWT_CYCCNT + period_cycles;

  for (uint16_t n = 0; n < SAMPLE_TIMING_ITERATIONS; ++n) {
    // Busy-wait for the start of the period.
    // Differences of cycle counts stay correct when the 32-bit counter wraps
    const uint32_t period_start = run_start + n * period_cycles;
    while ((int32_t)(ARM_DWT_CYCCNT - period_start) < 0) {
    }

    if (currents_first) {
      read_currents(current_drivers, currents[n], run_start);
    }

    // Read the magnetic sensor, which starts its next measurement
    magnetic[n].start_cycles = ARM_DWT_CYCCNT - run_start;
    magnetic[n].status       = read_magnetic(&magnetic[n]);
    magnetic[n].end_cycles   = ARM_DWT_CYCCNT - run_start;

    if (!currents_first) {
      read_currents(current_drivers, currents[n], run_start);
    }
  }

  // Output results over serial
  Serial.printf("# param iterations=%u\n", SAMPLE_TIMING_ITERATIONS);
  Serial.printf("# param rate_hz=%lu\n", LOOP_RATE_HZ);
  Serial.println("# param trigger=i2c");
  print_sensor_params(enable_temperature);
  Serial.printf("# param i2c_byte_us=%.3f\n", cycles_to_us(byte_cycles));
  Serial.printf("# param timing_i2c_clock_hz=%lu\n", TIMING_I2C_CLOCK_HZ);
  Serial.printf("# param timing_i2c_byte_us=%.3f\n", cycles_to_us(timing_byte_cycles));
  Serial.printf("# param adc_resolution_bits=%u\n", INA214::ADC_RESOLUTION_BITS);
  Serial.printf("# param adc_averaging=%u\n", INA214::ADC_AVERAGING);

  // The end of the whole measurement, which is the end of its last channel
  Serial.println("# table conversions");
  Serial.println("iteration,sensor,t_running_us,t_finished_us");
  for (uint16_t n = 0; n < CONVERSION_ITERATIONS; ++n) {
    const ChannelEnd &end = conversions[n].channels[num_channels - 1];
    Serial.printf(
      "%u,%s,%.3f,%.3f\n",
      n,
      SENSOR,
      cycles_to_us(end.running_cycles),
      cycles_to_us(end.finished_cycles)
    );
  }
  Serial.println("# end");

  Serial.println("# table channels");
  Serial.println("iteration,sensor,channel,t_running_us,t_finished_us");
  for (uint16_t n = 0; n < CONVERSION_ITERATIONS; ++n) {
    for (uint8_t c = 0; c < num_channels; ++c) {
      Serial.printf(
        "%u,%s,%s,%.3f,%.3f\n",
        n,
        SENSOR,
        CHANNEL_NAMES[c],
        cycles_to_us(conversions[n].channels[c].running_cycles),
        cycles_to_us(conversions[n].channels[c].finished_cycles)
      );
    }
  }
  Serial.println("# end");

  // The measurement a read starts begins as the read ends
  Serial.println("# table magnetic");
  Serial.println("iteration,sensor,t_read_start_us,t_read_end_us,t_trigger_us,frame_count,channel,status");
  for (uint16_t n = 0; n < SAMPLE_TIMING_ITERATIONS; ++n) {
    Serial.printf(
      "%u,%s,%.3f,%.3f,%.3f,%u,%u,%s\n",
      n,
      SENSOR,
      cycles_to_us(magnetic[n].start_cycles),
      cycles_to_us(magnetic[n].end_cycles),
      cycles_to_us(magnetic[n].end_cycles),
      magnetic[n].frame_count,
      magnetic[n].channel,
      Mag::status_name(magnetic[n].status)
    );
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

static void bench_sample_timing_i2c_no_temperature(void) {
  bench_sample_timing_i2c(Mag::TemperatureMeasurement::DISABLED, false);
}

static void bench_sample_timing_i2c_with_temperature(void) {
  bench_sample_timing_i2c(Mag::TemperatureMeasurement::ENABLED, false);
}

// As the controller of the toolbox samples on boards 4.0-4.3: the currents, then the field, with the temperature
static void bench_sample_timing_i2c_currents_first(void) {
  bench_sample_timing_i2c(Mag::TemperatureMeasurement::ENABLED, true);
}

struct Benchmark {
  const char *name;
  void (*run)(void);
};

constexpr Benchmark BENCHMARKS[] = {
  {"read_time",                          bench_read_time                         },
  {"sample_timing_i2c_no_temperature",   bench_sample_timing_i2c_no_temperature  },
  {"sample_timing_i2c_with_temperature", bench_sample_timing_i2c_with_temperature},
  {"sample_timing_i2c_currents_first",   bench_sample_timing_i2c_currents_first  },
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
