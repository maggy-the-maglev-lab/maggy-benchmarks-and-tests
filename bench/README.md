# Benchmarks

These benchmark programs are designed with two purposes in mind:
1) Measure the performance of different parts of the system, and
2) Produce data to compare between runs, settings and board revisions.


Benchmarking firmware lies in `bench/<board>/`, built by the environment `bench_<board>`. Some boards may share benchmarking firmware if their setup is similar enough. Building and uploading one of these environments can be done in one of two ways:
1) Through a PlatformIO command line (PIO sidebar tab > Quick Access > Miscellaneous > New Terminal), you may run either of the following benchmarks:

```bash
    pio run -e bench_v4_4_0_rc_1 -t upload
    pio run -e bench_v4_1_TLV493D_mux_bypassed -t upload
```

2) By clicking through the PlatformIO menu (PIO sidebar tab > Project Tasks), you can select the relevant environment and click upload or upload and monitor (both of which will also build the project first) to flash the Teensy.

## Traceability

The python program `stamp_commit.py` is supposed to be run automatically before any benchmarking firmware is run.
This program sets environment variables that are embedded into the firmware and should be included in any dataset produced.

It will embed the hash of the commit the firmware was built from and whether the working tree was clean at build time.

To ensure as reproducible builds as possible, commit any changes before running benchmarking firmware.

## Commands

Benchmarking firmware waits for commands from the host. To be able to send commands to the teensy, open a terminal with

```bash
    pio device monitor --echo
```

| Command | Reply |
|---|---|
| `info` | information about the current firmware and hardware |
| `run <benchmark>` | information with settings for the run, and a table with results. |

A benchmark keeps its data in
RAM while it measures and prints it afterwards, so printing does not disturb the benchmark.

## Capturing a run

`capture.py` runs a benchmark on the connected Teensy and stores the results from the benchmark in a folder under `results/`.

Run the capture script with

```bash
uv run bench/capture.py <benchmark_name>...
```
or
```bash
uv run bench/capture.py read_time 'sample_timing_*'
```

| File | |
|---|---|
| `manifest.json` | meta-information about the benchmark, like the firmware, the hardware, etc. |
| `<table>.csv` | results |
| `report.md` | a file for jotting down notes about the benchmark after the fact, like any special features on the specific board |
