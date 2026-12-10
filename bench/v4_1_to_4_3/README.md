## Benchmarks

Boards 4.1 to 4.3 share this firmware. So far it only supports the TLV493D-A1B6 without the I2C switch. For this to work with board v4.1, it has to be modified to bypass the switch (`bench_v4_1_TLV493D_mux_bypassed`), so only the centre sensor is connected to the bus.

The sensor runs in master controlled mode, where each read starts the next measurement. 

### `read_time`

Reports the time it takes for an I2C read of the sensor (7 bytes, registers 0H to 6H).

The sensor is read multiple times, with a pause before each read. The pause ensures that the measurement started by one read has finished before the next.

| Column | Unit | |
|---|---|---|
| `iteration` | | round, from 0 |
| `sensor` | | reference designator |
| `t_read_start_us`, `t_read_end_us` | µs | from the start of the run |
| `status` | | driver status, `OK` or the error |

### `sample_timing_i2c_*`

Shows when every sample is taken during a period of a high-frequency loop. Every period the magnetic sensor is read, which starts its next measurement, and then the current sensors are read (before it in `sample_timing_i2c_currents_first`). A read returns the measurement started in the period before.

The time at which each channel of a measurement ends is estimated before the periods start. A read command starts a measurement, and polls of FRM (the frame counter) and CH (the channel converting) follow until FRM changes. A poll only reads registers 0H to 3H, since reading 6H is what starts the next measurement. A channel has finished once CH has moved past it, or FRM has changed; CH reads 0 both while Bx converts and after the measurement, so when Bx starts cannot be seen.

The measurements are timed with the bus at 1 MHz (`timing_i2c_clock_hz`). A read always starts at 0H, so at 400 kHz the first poll after a trigger gets to 3H about 90 µs later, after Bx has finished. The measurement runs inside the sensor, so its timing does not depend on the clock of the bus.

A poll is timed by when it ends, but the sensor sent FRM and CH one byte earlier, when that byte started. The run measures that byte (`timing_i2c_byte_us`) as the difference between a read and a poll, which share their START, address and STOP, and `bench/tools/timeline.py` moves the polls that much earlier. The byte at the clock of the run (`i2c_byte_us`) gives when a read of the loop got each register, for how long before that the measurement had finished.

The tables are the same as on board 4.4, with a measurement in place of a conversion, except for:

| Table | Column | Unit | |
|---|---|---|---|
| `conversions` | `t_running_us`, `t_finished_us` | µs | the end of the polls around the end of the measurement, from the end of the read that started it. FRM and CH are the last byte of a poll |
| `channels` | `channel` | | `bx`, `by`, `bz`, then `temperature` if it was measured. One row per channel and timed measurement. The last channel ends with the measurement, so its row is the one in `conversions` |
| `channels` | `t_running_us`, `t_finished_us` | µs | the end of the last poll that found the channel converting, 0 if none did, and of the first that found it finished |
| `magnetic` | `t_trigger_us` | µs | start of the measurement triggered in this period: the end of the read |
| `magnetic` | `frame_count` | | FRM of the measurement that was read, in place of `set_count`. A fresh read is one higher (modulo 4) than the read before it |
| `magnetic` | `channel` | | CH when the read reached 3H: 0 if the measurement had finished, else the channel still converting. A read with CH not 0 has status `CONVERSION_RUNNING`, and may mix results of two measurements, since the sensor has no shadow registers |

### `sample_timing_i2c_no_temperature`

The temperature is not measured, so a measurement only covers Bx, By and Bz.

### `sample_timing_i2c_with_temperature`

The temperature is measured after Bx, By and Bz. A measurement then lasts longer, and with a 400 µs period it may still be running when the next period reads the sensor. The `channel` and `frame_count` columns show whether it was.

### `sample_timing_i2c_currents_first`

Same as `sample_timing_i2c_with_temperature`, but every period reads the currents before the field.
