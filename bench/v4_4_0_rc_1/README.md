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
