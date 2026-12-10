"""Draw the timeline of sample-timing runs.

uv run bench/tools/timeline.py [<run_folder>...]

Without run folders, draws the newest run of each sample_timing_* benchmark.
"""

import argparse
import csv
import json
import sys
from dataclasses import dataclass
from datetime import UTC, datetime
from pathlib import Path
from statistics import mean, stdev
from typing import Any

from matplotlib import rc_context
from matplotlib.axes import Axes
from matplotlib.container import BarContainer
from matplotlib.figure import Figure
from matplotlib.ticker import MultipleLocator
from matplotlib.typing import RcKeyType

BENCH = Path(__file__).resolve().parent.parent
REPO = BENCH.parent
RESULTS = REPO / "results"
FIGURES = REPO / "figures"

# SET_COUNT of the TMAG5170 is a 3-bit counter, and FRM of the TLV493D a 2-bit one
COUNTERS = {"set_count": 1 << 3, "frame_count": 1 << 2}

# Field channels of the TLV493D, in the order a measurement converts them. The temperature follows them, if measured
FIELD_CHANNELS = ("bx", "by", "bz")
CHANNEL_LABELS = {"bx": "$B_x$", "by": "$B_y$", "bz": "$B_z$"}

# Bytes from where a TLV493D read (registers 0H-6H) gets a register to the end of the read. The sensor puts each
# register on the bus as its byte starts: 2H, the high bits of Bz, 5 bytes before the end, and 3H, FRM and CH, 4 before
BYTES_AFTER_BZ = 5
BYTES_AFTER_FRAME_COUNT = 4

# Colours
CONVERSION = "#2a78d6"
SPI_READ = "#eb6834"
ADC_READ = "#1baf7a"
PREVIOUS_PERIOD = "#ececec"
FADED = 0.35  # opacity of the samples of other periods

# Sizes, for a figure as wide as the text on an A4 page
WIDTH_INCHES = 6.3
ROW_INCHES = 0.24
BAR_HEIGHT = 0.6  # of a row
STYLE: dict[RcKeyType, Any] = {
    "font.size": 9,
    "axes.labelsize": 9,
    "xtick.labelsize": 8,
    "ytick.labelsize": 8,
    "legend.fontsize": 8,
}


@dataclass
class Conversion:
    """Computes a guess at the end-time for a conversion.
    Polling for when a conversion finishes only gives resolution up to the time the polling takes,
    so the conversion could have finished any time between two polls. To compensate, the firmware starts polling a little
    later for every timed conversion, which should give a more accurate measure of the time each iteration takes."""

    running: list[float]  # last poll that found it running, one per timed conversion
    finished: list[float]  # first poll that found it finished

    @property
    def duration(self) -> float:
        """Middle of the bounds. A conversion that no poll found running does not move it, as its 0 is never the latest"""
        return sum(self.bounds) / 2

    @property
    def bounds(self) -> tuple[float, float]:
        """Latest poll that found it running, and earliest that found it finished"""
        return max(self.running), min(self.finished)


@dataclass
class MagneticRead:
    start: float  # [us] from the start of the first period
    end: float
    trigger: float  # start of the conversion triggered in the same period
    count: int  # SET_COUNT or FRM of the conversion that was read
    ok: bool


@dataclass
class CurrentRead:
    start: float  # [us] from the start of the first period
    end: float


@dataclass
class Run:
    folder: Path
    benchmark: str
    board: str
    commit: str
    dirty: bool
    bus: str  # of the magnetic sensors, SPI or I2C
    counts: int  # values the counter of the conversions takes
    period_duration: float  # [us]
    conversions: dict[str, Conversion]  # by sensor
    magnetic: dict[str, list[MagneticRead]]  # by sensor, one read per period
    currents: dict[str, list[CurrentRead]]
    # By sensor, then channel in the order converted, if they were timed
    channels: dict[str, dict[str, Conversion]]
    # [us] of one byte on the bus at the clock of the run, if it was measured
    byte_time: float | None
    # [us] the polls were moved earlier by, to when the sensor sent FRM and CH
    poll_correction: float

    @property
    def periods(self) -> int:
        return len(next(iter(self.magnetic.values())))

    def field_end(self, sensor: str) -> float:
        """End of the last field channel, from the trigger [us]. Without timed channels, the end of the conversion"""
        channels = self.channels.get(sensor, {})
        if FIELD_CHANNELS[-1] in channels:
            return channels[FIELD_CHANNELS[-1]].duration
        return self.conversions[sensor].duration

    def field_channel_ends(self, sensor: str) -> list[float]:
        """Ends of the field channels before the last, from the trigger [us], if they were timed"""
        channels = self.channels.get(sensor, {})
        return [
            channels[name].duration for name in FIELD_CHANNELS[:-1] if name in channels
        ]

    def field_middle(self, sensor: str) -> float:
        """When the field is taken as sampled, from the trigger [us]: the mean midpoint of the field channels, the first
        taken to start at the trigger. Without timed channels, the midpoint of the conversion"""
        channels = self.channels.get(sensor)
        if not channels:
            return self.conversions[sensor].duration / 2
        starts = [0.0] + [channel.duration for channel in channels.values()]
        return mean(
            (start + channel.duration) / 2
            for start, (name, channel) in zip(starts, channels.items())
            if name in FIELD_CHANNELS
        )


@dataclass
class Spread:
    """Mean and standard deviation of an instant over the periods of a run [us]"""

    mean: float
    std: float


@dataclass
class Bar:
    start: Spread
    end: Spread

    @property
    def middle(self) -> float:
        return (self.start.mean + self.end.mean) / 2


@dataclass
class Samples:
    """Collection of samples for a period.
    Recorded times are relative to the start of the period, so a conversion started in the previous period
    gets a negative time."""

    # By magnetic sensor: the field, from the trigger to the end of its last channel
    conversions: dict[str, Bar]
    # By magnetic sensor: the rest of the measurement, the temperature if it was measured
    temperatures: dict[str, Bar]
    # By magnetic sensor: ends of the field channels before the last, if they were timed
    channel_ends: dict[str, list[float]]
    # By magnetic sensor: when the field is taken as sampled
    field_middles: dict[str, float]
    magnetic_reads: dict[str, Bar]
    current_reads: dict[str, Bar]  # by current sensor

    @property
    def field_sampled(self) -> float:
        """Mean of when the field is taken as sampled, over the magnetic sensors [us]"""
        return mean(self.field_middles.values())

    @property
    def currents_sampled(self) -> float:
        """Mean midpoint of the current reads [us]"""
        return mean(bar.middle for bar in self.current_reads.values())

    @property
    def lead(self) -> float:
        """How early the magnetic field was sampled compared to the currents [us]"""
        return self.currents_sampled - self.field_sampled


def read_table(folder: Path, name: str) -> list[dict[str, str]]:
    path = folder / f"{name}.csv"
    if not path.is_file():
        sys.exit(f"{folder} has no {path.name} ")
    with open(path, newline="") as file:
        return list(csv.DictReader(file))


def poll_bounds(rows: list[dict[str, str]], correction: float) -> Conversion:
    """Polls bounding one end in every timed conversion, moved `correction` [us] earlier.
    A running poll of 0, which means that no poll found it running, stays 0."""
    running = [float(row["t_running_us"]) for row in rows]
    return Conversion(
        [time - correction if time > 0 else 0.0 for time in running],
        [float(row["t_finished_us"]) - correction for row in rows],
    )


def load_run(folder: Path) -> Run:
    manifest_path = folder / "manifest.json"
    if not manifest_path.is_file():
        sys.exit(f"{folder} has no manifest.json")
    manifest = json.loads(manifest_path.read_text())
    params = manifest["params"]

    # A TLV493D poll is timed by when it ends, one byte after the sensor sent FRM and CH. Runs that measured that byte
    # are corrected for it, and the end of a measurement becomes when the sensor finished it, to within about a bit.
    correction = params.get("timing_i2c_byte_us", 0.0)

    conversion_rows: dict[str, list[dict[str, str]]] = {}
    for row in read_table(folder, "conversions"):
        conversion_rows.setdefault(row["sensor"], []).append(row)

    channel_rows: dict[str, dict[str, list[dict[str, str]]]] = {}
    if (folder / "channels.csv").is_file():
        for row in read_table(folder, "channels"):
            channel_rows.setdefault(row["sensor"], {}).setdefault(
                row["channel"], []
            ).append(row)

    rows = read_table(folder, "magnetic")
    counter = "frame_count" if "frame_count" in rows[0] else "set_count"
    magnetic: dict[str, list[MagneticRead]] = {}
    for row in rows:
        magnetic.setdefault(row["sensor"], []).append(
            MagneticRead(
                float(row["t_read_start_us"]),
                float(row["t_read_end_us"]),
                float(row["t_trigger_us"]),
                int(row[counter]),
                row["status"] == "OK",
            )
        )

    currents: dict[str, list[CurrentRead]] = {}
    for row in read_table(folder, "currents"):
        currents.setdefault(row["sensor"], []).append(
            CurrentRead(float(row["t_read_start_us"]), float(row["t_read_end_us"]))
        )

    return Run(
        folder,
        manifest["benchmark"],
        manifest["firmware"]["board"],
        manifest["firmware"]["commit"],
        manifest["firmware"]["dirty"],
        "I2C" if "i2c_clock_hz" in params else "SPI",
        COUNTERS[counter],
        1e6 / params["rate_hz"],
        {
            sensor: poll_bounds(rows, correction)
            for sensor, rows in conversion_rows.items()
        },
        magnetic,
        currents,
        {
            sensor: {
                channel: poll_bounds(rows, correction)
                for channel, rows in channels.items()
            }
            for sensor, channels in channel_rows.items()
        },
        params.get("i2c_byte_us"),
        correction,
    )


def newest_runs() -> list[Path]:
    """Finds the newest run of each sample_timing_* benchmark"""
    folders = sorted(
        RESULTS.glob("*/*_sample_timing_*"), key=lambda folder: folder.name
    )
    if not folders:
        sys.exit(f"{RESULTS.relative_to(REPO)}/ has no sample_timing_* runs")

    newest: dict[str, Path] = {}
    for folder in sorted(folders[-1].parent.glob("*_sample_timing_*")):
        benchmark = folder.name.split("_", 1)[1].rsplit("_", 1)[0]
        newest[benchmark] = folder
    return list(newest.values())


def source_period(reads: list[MagneticRead], n: int) -> int | None:
    """Determines the period whose trigger started the conversion read in period n."""
    if reads[n].trigger < reads[n].start:
        return n  # triggered before the read, in the same period
    return n - 1 if n > 0 else None


def spread(times: list[float]) -> Spread:
    return Spread(mean(times), stdev(times))


def period_samples(run: Run) -> Samples:
    """Folds every period of the run onto one, converting the readings into statistics with a mean and stdev.
    Period 0 is left out, since it may read a conversion triggered before the run started."""
    periods = range(1, run.periods)

    def bar(starts: list[float], ends: list[float]) -> Bar:
        return Bar(spread(starts), spread(ends))

    conversions = {}
    temperatures = {}
    channel_ends = {}
    field_middles = {}
    magnetic_reads = {}
    for sensor, reads in run.magnetic.items():
        triggers = []
        starts = []
        ends = []
        for n in periods:
            m = source_period(reads, n)
            if m is None:
                continue
            origin = n * run.period_duration
            triggers.append(reads[m].trigger - origin)
            starts.append(reads[n].start - origin)
            ends.append(reads[n].end - origin)

        # The conversion ends a fixed time after its trigger, timed before the loop
        trigger = spread(triggers)
        field_end = Spread(trigger.mean + run.field_end(sensor), trigger.std)
        conversions[sensor] = Bar(trigger, field_end)
        temperatures[sensor] = Bar(
            field_end,
            Spread(trigger.mean + run.conversions[sensor].duration, trigger.std),
        )
        channel_ends[sensor] = [
            trigger.mean + end for end in run.field_channel_ends(sensor)
        ]
        field_middles[sensor] = trigger.mean + run.field_middle(sensor)
        magnetic_reads[sensor] = bar(starts, ends)

    current_reads = {
        sensor: bar(
            [reads[n].start - n * run.period_duration for n in periods],
            [reads[n].end - n * run.period_duration for n in periods],
        )
        for sensor, reads in run.currents.items()
    }
    return Samples(
        conversions,
        temperatures,
        channel_ends,
        field_middles,
        magnetic_reads,
        current_reads,
    )


def read_margins(run: Run) -> tuple[list[float], list[float]] | None:
    """How long before a TLV493D read got FRM, and the high bits of Bz, the sensor had finished them [us], for every
    period whose read returned a measurement triggered in the run. A negative margin means the read got them before
    then. None if the run did not measure the time of a byte, which only I2C runs do."""
    if run.byte_time is None:
        return None

    frame_count = []
    bz = []
    for sensor, reads in run.magnetic.items():
        for n, read in enumerate(reads):
            m = source_period(reads, n)
            if m is None:
                continue
            trigger = reads[m].trigger
            frame_count.append(
                read.end
                - BYTES_AFTER_FRAME_COUNT * run.byte_time
                - (trigger + run.conversions[sensor].duration)
            )
            bz.append(
                read.end
                - BYTES_AFTER_BZ * run.byte_time
                - (trigger + run.field_end(sensor))
            )
    return (frame_count, bz) if frame_count else None


def summary(run: Run, samples: Samples) -> str:
    ages = []
    fresh = 0
    stale = 0
    skipped = 0
    failed = 0
    for sensor, reads in run.magnetic.items():
        for n, read in enumerate(reads):
            if not read.ok:
                failed += 1
                continue

            m = source_period(reads, n)
            if m is not None:
                ages.append(read.end - (reads[m].trigger + run.field_middle(sensor)))

            if n > 0 and reads[n - 1].ok:
                steps = (read.count - reads[n - 1].count) % run.counts
                if steps == 0:
                    stale += 1
                elif steps == 1:
                    fresh += 1
                else:
                    skipped += 1

    spi_reads = [
        read.end - read.start for reads in run.magnetic.values() for read in reads
    ]
    adc_reads = [
        read.end - read.start for reads in run.currents.values() for read in reads
    ]
    durations = [conversion.duration for conversion in run.conversions.values()]
    ends = [end for conversion in run.conversions.values() for end in conversion.bounds]
    jitter = [bar.start.std for bar in samples.conversions.values()] + [
        instant.std
        for bar in (*samples.magnetic_reads.values(), *samples.current_reads.values())
        for instant in (bar.start, bar.end)
    ]

    state = "uncommitted changes" if run.dirty else "clean"
    order = "before" if samples.lead >= 0 else "after"
    lines = [
        f"{run.benchmark} on {run.board}, {run.commit[:7]} ({state})",
        f"  {run.folder.name}",
        f"  {run.periods} periods of {run.period_duration:.0f} us",
    ]
    lines.append(
        f"  conversion          ends {mean(durations):.1f} us after its trigger "
        f"({min(ends):.1f} to {max(ends):.1f} us)"
    )
    if run.poll_correction:
        lines.append(
            f"  polls               moved {run.poll_correction:.1f} us earlier, one byte, "
            "to when the sensor sent FRM and CH"
        )
    for sensor, channels in run.channels.items():
        sensor_name = f" of {sensor}" if len(run.channels) > 1 else ""
        lines.append(
            f"  channels{sensor_name:<12}{', '.join(channels)} end "
            f"{', '.join(f'{channel.duration:.1f}' for channel in channels.values())} us "
            "after the trigger"
        )
    margins = read_margins(run)
    if margins:
        frame_count, bz = margins
        lines.append(
            f"  read margin         FRM read {min(frame_count):.0f} us after the measurement "
            f"ended, Bz {min(bz):.0f} us after Bz did (least of any period)"
        )
    lines.append(f"  magnetic read       {mean(spi_reads):.1f} us per sensor")
    lines.append(f"  current read        {mean(adc_reads):.1f} us per sensor")
    lines.append(
        f"  field sample        {mean(ages):.0f} us old when read "
        f"({min(ages):.0f} to {max(ages):.0f} us)"
    )
    lines.append(
        f"  field and currents  field sampled {abs(samples.lead):.0f} us {order} the "
        f"currents of the same period ({abs(samples.lead) / run.period_duration:.2f} "
        "periods)"
    )
    lines.append(
        f"  jitter              {max(jitter):.2f} us standard deviation at most, "
        "of any trigger or read"
    )
    lines.append(
        f"  reads               {fresh} fresh, {stale} stale, "
        f"{skipped} skipped a conversion, {failed} failed"
    )
    return "\n".join(lines)


def draw_bars(
    axes: Axes,
    rows: list[float],
    bars: list[Bar],
    colour: str,
    label: str,
    shifts: tuple[float, ...] = (0.0,),
    alpha: float = 1.0,
    hatch: str | None = None,
) -> BarContainer:
    """Draw every bar from its mean start to its mean end, once for every shift [us]"""
    fill: dict[str, Any] = (
        {
            "facecolor": "none",
            "edgecolor": colour,
            "hatch": hatch,
            "linewidth": 0.8,
            "zorder": 3,
        }
        if hatch
        else {"color": colour, "zorder": 2}
    )
    return axes.barh(
        [row for _ in shifts for row in rows],
        [bar.end.mean - bar.start.mean for bar in bars] * len(shifts),
        left=[bar.start.mean + shift for shift in shifts for bar in bars],
        height=BAR_HEIGHT,
        alpha=alpha,
        label=label,
        **fill,
    )


def draw(run: Run, samples: Samples, output: Path) -> None:
    """Draw the samples of period k together with the samples for period k-1."""
    period = run.period_duration
    magnetic_rows = [float(row) for row in range(len(samples.conversions))]
    lead_row = len(magnetic_rows) + 0.25
    current_rows = [
        len(magnetic_rows) + 1.25 + row for row in range(len(samples.current_reads))
    ]
    conversions = list(samples.conversions.values())
    magnetic_reads = list(samples.magnetic_reads.values())
    current_reads = list(samples.current_reads.values())

    # Temperature conversions
    temperatures = [
        (row, bar)
        for row, bar in zip(magnetic_rows, samples.temperatures.values())
        if bar.end.mean - bar.start.mean > 0.5
    ]
    temperature_rows = [row for row, _ in temperatures]
    temperature_bars = [bar for _, bar in temperatures]

    waits = [
        (row, temperature.end.mean, read.start.mean)
        for row, temperature, read in zip(
            magnetic_rows, samples.temperatures.values(), magnetic_reads
        )
        if temperature.end.mean < read.start.mean
    ]

    with rc_context(STYLE):
        rows = len(magnetic_rows) + 1 + len(current_rows)
        figure = Figure(
            figsize=(WIDTH_INCHES, rows * ROW_INCHES + 1.4), layout="constrained"
        )
        axes = figure.add_subplot()

        # Period boundaries
        axes.axvspan(-period, 0, color=PREVIOUS_PERIOD, linewidth=0, zorder=0)
        axes.axvline(0, color="black", linewidth=1.2, zorder=1)

        # Show structure of samples in the previous period
        other_conversions = draw_bars(
            axes,
            magnetic_rows,
            conversions,
            CONVERSION,
            "Conversion of another period",
            (-period, period),
            FADED,
        )
        other_spi_reads = draw_bars(
            axes,
            magnetic_rows,
            magnetic_reads,
            SPI_READ,
            f"{run.bus} read of another period",
            (-period, period),
            FADED,
        )
        other_adc_reads = draw_bars(
            axes,
            current_rows,
            current_reads,
            ADC_READ,
            "ADC read of another period",
            (-period, period),
            FADED,
        )

        conversion_bars = draw_bars(
            axes, magnetic_rows, conversions, CONVERSION, "Conversion: field sampled"
        )
        handles = [conversion_bars, other_conversions]
        if temperatures:
            draw_bars(
                axes,
                temperature_rows,
                temperature_bars,
                CONVERSION,
                "",
                (-period, period),
                FADED,
                hatch="////",
            )
            handles.append(
                draw_bars(
                    axes,
                    temperature_rows,
                    temperature_bars,
                    CONVERSION,
                    "Conversion of the temperature",
                    hatch="////",
                )
            )

        # Gaps between the field channels, in every period drawn, and which channel each part is
        for row, sensor in zip(magnetic_rows, samples.conversions):
            channel_ends = samples.channel_ends[sensor]
            if not channel_ends:
                continue
            axes.vlines(
                [
                    end + shift
                    for shift in (-period, 0.0, period)
                    for end in channel_ends
                ],
                row - BAR_HEIGHT / 2,
                row + BAR_HEIGHT / 2,
                color="white",
                linewidth=1.5,
                zorder=2.5,
            )
            # Labels start each part, clear of the midpoint marked in the middle of the field
            starts = [samples.conversions[sensor].start.mean, *channel_ends]
            for channel, start in zip(FIELD_CHANNELS, starts):
                axes.text(
                    start + 0.01 * period,
                    row,
                    CHANNEL_LABELS[channel],
                    color="white",
                    fontsize=7,
                    ha="left",
                    va="center",
                    zorder=4,
                )

        waiting = axes.hlines(
            [row for row, _, _ in waits],
            [start for _, start, _ in waits],
            [end for _, _, end in waits],
            color=CONVERSION,
            linewidth=1,
            label="Result waiting in the sensor",
            zorder=2,
        )
        if waits:
            handles.append(waiting)
        spi_bars = draw_bars(
            axes, magnetic_rows, magnetic_reads, SPI_READ, f"{run.bus} read"
        )
        adc_bars = draw_bars(
            axes, current_rows, current_reads, ADC_READ, "ADC read: current sampled"
        )

        # The midpoints the lead is computed from, and their means
        (midpoints,) = axes.plot(
            [*samples.field_middles.values(), *(bar.middle for bar in current_reads)],
            magnetic_rows + current_rows,
            linestyle="none",
            marker="o",
            markersize=4,
            markerfacecolor="white",
            markeredgecolor="black",
            label="Midpoint of a sample",
            zorder=5,
        )
        means = axes.vlines(
            [samples.field_sampled, samples.currents_sampled],
            [-0.5, lead_row],
            [lead_row, current_rows[-1] + 0.5],
            color="black",
            linestyle="--",
            linewidth=1,
            label="Mean of the midpoints",
            zorder=3,
        )
        axes.annotate(
            "",
            xy=(samples.currents_sampled, lead_row),
            xytext=(samples.field_sampled, lead_row),
            arrowprops={
                "arrowstyle": "<->",
                "color": "black",
                "linewidth": 0.8,
                "shrinkA": 0,
                "shrinkB": 0,
            },
        )
        # Draw lead beside its arrow, to prevent them from overlapping
        axes.text(
            max(samples.field_sampled, samples.currents_sampled) + 0.015 * period,
            lead_row,
            f"lead ${samples.lead:.0f}$ µs",
            fontsize=8,
            ha="left",
            va="center",
        )

        axes.set_yticks(
            magnetic_rows + current_rows,
            list(samples.conversions) + list(samples.current_reads),
        )
        axes.set_ylim(current_rows[-1] + 0.6, -0.6)
        axes.tick_params(axis="y", length=0)
        groups = axes.secondary_yaxis("right")
        groups.set_yticks(
            [mean(magnetic_rows), mean(current_rows)],
            ["Magnetic", "Current"],
            rotation=90,
            va="center",
        )
        groups.tick_params(length=0)

        axes.set_xlim(-period, period)
        axes.xaxis.set_major_locator(MultipleLocator(100))
        axes.set_xlabel("Time from the start of period $k$ [µs]")
        axes.grid(axis="x", color="#d0d0d0", linewidth=0.5)
        axes.set_axisbelow(True)
        periods = axes.secondary_xaxis("top")
        periods.set_xticks([-period, 0, period], ["", "", ""])
        periods.set_xticks(
            [-period / 2, period / 2], ["Period $k-1$", "Period $k$"], minor=True
        )
        periods.tick_params(which="major", length=6, width=1.2)
        periods.tick_params(which="minor", length=0)

        figure.legend(
            handles=[
                *handles,
                spi_bars,
                other_spi_reads,
                midpoints,
                adc_bars,
                other_adc_reads,
                means,
            ],
            loc="outside lower center",
            ncols=3,
        )
        figure.savefig(output)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument(
        "runs",
        nargs="*",
        type=Path,
        help="folders of sample_timing_* runs. Uses the newest run of each if none are given",
    )
    args = parser.parse_args()

    runs = [load_run(folder) for folder in args.runs or newest_runs()]
    if len({run.benchmark for run in runs}) < len(runs):
        parser.error(
            "every run is drawn to figures/<timestamp>/<benchmark>/: "
            "give one run of each benchmark"
        )

    drawn = datetime.now(UTC)
    for run in runs:
        samples = period_samples(run)
        text = summary(run, samples)
        print(text)

        folder = FIGURES / f"{drawn:%Y%m%dT%H%M%SZ}" / run.benchmark
        folder.mkdir(parents=True, exist_ok=True)
        (folder / "summary.txt").write_text(text + "\n")
        draw(run, samples, folder / "timeline.svg")
        print(f"  drawn to {folder.relative_to(REPO)}/")
    return 0


if __name__ == "__main__":
    sys.exit(main())
