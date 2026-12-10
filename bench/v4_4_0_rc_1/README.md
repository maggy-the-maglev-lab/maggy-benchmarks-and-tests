## Benchmarks

### `read_time`

This benchmark exists to get a picture about the performance of the sensors, and reports the time it takes for an SPI read to fetch a finished conversion. It uses the SPI trigger mode for the sensors, which reads out the previously converted value and starts a new conversion afterward. 

Every sensor is read one after the other multiple times, with a pause before each round. The pause ensures that each new read happens after the ADC conversion is finished. 

Table `reads`, one row per read:

| Column | Unit | |
|---|---|---|
| `iteration` | | round, from 0 |
| `sensor` | | reference designator |
| `t_read_start_us`, `t_read_end_us` | µs | from the start of the run |
| `status` | | driver status, `OK` or the error |

### `sample_timing_spi`, `sample_timing_alert`, `sample_timing_blocking`, `sample_timing_blocking_currents_first`

These benchmarks show when every sample is taken during a period of a high-frequency loop, including:
- When each magnetic sensor measures the field
- When the magnetic sensors are read (over SPI)
- When the current of each solenoid is read

They exist to measure the mismatch between when the magnetic field is sampled compared to when the current through the solenoids are sampled. 

The benchmarks differ in how the conversions of the magnetic sensors are started:

| Benchmark | |
|---|---|
| `sample_timing_spi` | each read starts the next conversion of the sensor it reads (SPI trigger mode) |
| `sample_timing_alert` | all sensors are read, then one ALERT pulse starts the next conversion |
| `sample_timing_blocking` | one ALERT pulse starts a conversion for all sensors, and a blocking wait happens until the conversions are finished and a readout happens. |
| `sample_timing_blocking_currents_first` | similar to `sample_timing_blocking`, but the current sensors are read after initiating a conversion, after which the system waits for the remaining conversion time before reading out the results |

With the first two, a read returns the conversion that was started in the period before.

Output:
Table `conversions`, with one row per timed conversion:

| Column | Unit | |
|---|---|---|
| `iteration` | | round, from 0 |
| `sensor` | | reference designator |
| `t_running_us` | µs | last poll that found the conversion running, from its trigger |
| `t_finished_us` | µs | first poll that found it finished, from its trigger |

Table `magnetic`, with one row per read of a magnetic sensor:

| Column | Unit | |
|---|---|---|
| `iteration` | | period, from 0 |
| `sensor` | | reference designator |
| `t_read_start_us`, `t_read_end_us` | µs | from the start of the first period |
| `t_trigger_us` | µs | start of the conversion triggered in this period: the end of the read (SPI) or of the ALERT pulse |
| `set_count` | | `SET_COUNT` of the conversion that was read. A fresh read is one higher (modulo 8) than the read before it |
| `status` | | driver status, `OK` or the error |

Table `currents`, with one row per read of a current sensor:

| Column | Unit | |
|---|---|---|
| `iteration` | | period, from 0 |
| `sensor` | | reference designator |
| `t_read_start_us`, `t_read_end_us` | µs | from the start of the first period |
| `current_A` | A | |
