<h1 align="center">Maggy Benchmarks and Tests 🧪</h1>

<p align="center"><strong>Hardware tests, sensor drivers and benchmarks for the Maggy maglev lab.</strong></p>

This repository contains firmware for checking that a Maggy board works, and for measuring how it performs. For an introduction to the project as a whole, the lab material and the other repositories, see the [Maggy organisation page](https://github.com/Maggy-the-maglev-lab).

The firmware requires a Teensy 4.1 and is built with [PlatformIO](https://platformio.org/). Each board revision (see [Maggy's hardware repository](https://github.com/maggy-the-maglev-lab/maggy-hardware)) has its own environment in [platformio.ini](./platformio.ini).

## Testing a board

The tests use the PlatformIO test runner. Connect the Teensy and run the environment matching the board:

```bash
pio test -e board_v4_4_0_rc_1
pio test -e board_v4_1_TLV493D
pio test -e board_v4_1_TLV493D_mux_bypassed
pio test -e board_v4_2_TLI493D
```

The same tests can be run from the PlatformIO sidebar tab, under Project Tasks > `<environment>` > Advanced > Test.

| Test | Boards | Description|
|---|---|---|
| `test_acceptance` | all | checks that the sensors on a newly assembled board works|
| `test_driver` | 4.4.0-rc.1 | verifies correct behaviour for some of the most essential driver features for the TMAG5170 |
| `test_update_rate` | 4.4.0-rc.1 | checks that all five sensors can be read fresh at the target rate |

The tests for a board live in `test/board/<board>/`. Some boards share tests.

Pure functions in the TMAG5170 and INA214 drivers have unit tests that can run on the host, without a board:

```bash
pio test -e native
```

## Benchmarks

The benchmarks measure parts of the system, such as how long a sensor read takes and when each sensor samples during a period of a control loop, and produce data to compare between runs, settings and board revisions. They are separate firmware, built by the `bench_<board>` environments, with corresponding python scripts for capturing their output:

```bash
pio run -e bench_v4_4_0_rc_1 -t upload
uv run bench/capture.py 'sample_timing_*'
uv run bench/tools/timeline.py
```

`capture.py` saves each run under `results/` with the commit the firmware was built from, and `timeline.py` plots the sample-timing runs. See [bench/README.md](./bench/README.md) for how to run them, and the README in each `bench/<board>/` folder for what each benchmark measures.

## Known Limitations

- The solenoids are never driven. The current sensors are only checked to read close to zero with the drivers off, so their gain and the solenoid drivers themselves are not tested.
- There are no tests for whether magnetic sensors measure correctly. A sensor with swapped axes, or fitted in the wrong position would not be detected.
- Boards 4.1 to 4.3 only have the acceptance test. The driver and update-rate tests exist for 4.4.0-rc.1 only.
- Board 4.3 has a header and shares the tests of 4.1 and 4.2, but has no environment in `platformio.ini` yet.
- The host unit tests cover the TMAG5170 and INA214 drivers. The TLV493D, TLx493D-A2B6 and TCA9548A drivers have no unit tests.
- The benchmark firmware for 4.1 to 4.3 only supports the TLV493D-A1B6 without the I2C switch, so a 4.1 has to be modified to bypass it.

## Development

The repository is laid out as follows:

- [lib/drivers/](./lib/drivers) contains sensor drivers.
- [include/boards/](./include/boards) contains one header per board revision.
- [test/](./test) contains test firmware
- [bench/](./bench) contains the benchmark firmware and the Python scripts for capturing and plotting runs.

The Python scripts run through [uv](https://docs.astral.sh/uv/). For clangd to find the PlatformIO headers, generate `compile_commands.json` with `uv run tools/compiledb.py`, and rerun it when `platformio.ini` changes or a file is added.
