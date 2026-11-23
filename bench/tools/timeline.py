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
        return mean(
            (running + finished) / 2
            for running, finished in zip(self.running, self.finished, strict=True)
        )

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

    @property
    def periods(self) -> int:
        return len(next(iter(self.magnetic.values())))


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

    conversions: dict[str, Bar]  # by magnetic sensor
    magnetic_reads: dict[str, Bar]
    current_reads: dict[str, Bar]  # by current sensor

    @property
    def field_sampled(self) -> float:
        """Mean midpoint of the conversions [us]"""
        return mean(bar.middle for bar in self.conversions.values())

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


def load_run(folder: Path) -> Run:
    manifest_path = folder / "manifest.json"
    if not manifest_path.is_file():
        sys.exit(f"{folder} has no manifest.json")
    manifest = json.loads(manifest_path.read_text())

    running: dict[str, list[float]] = {}
    finished: dict[str, list[float]] = {}
    for row in read_table(folder, "conversions"):
        running.setdefault(row["sensor"], []).append(float(row["t_running_us"]))
        finished.setdefault(row["sensor"], []).append(float(row["t_finished_us"]))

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
        "I2C" if "i2c_clock_hz" in manifest["params"] else "SPI",
        COUNTERS[counter],
        1e6 / manifest["params"]["rate_hz"],
        {sensor: Conversion(running[sensor], finished[sensor]) for sensor in running},
        magnetic,
        currents,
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
        conversion = run.conversions[sensor]
        conversions[sensor] = Bar(
            trigger, Spread(trigger.mean + conversion.duration, trigger.std)
        )
        magnetic_reads[sensor] = bar(starts, ends)

    current_reads = {
        sensor: bar(
            [reads[n].start - n * run.period_duration for n in periods],
            [reads[n].end - n * run.period_duration for n in periods],
        )
        for sensor, reads in run.currents.items()
    }
    return Samples(conversions, magnetic_reads, current_reads)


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
                middle = reads[m].trigger + run.conversions[sensor].duration / 2
                ages.append(read.end - middle)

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
    bounds = [
        finished - running
        for running, finished in (
            conversion.bounds for conversion in run.conversions.values()
        )
    ]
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
        f"({min(durations):.1f} to {max(durations):.1f} us)"
    )
    lines.append(
        f"  conversion end      found to within {max(bounds):.1f} us, between the "
        "polls that found it running and finished"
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
) -> BarContainer:
    """Draw every bar from its mean start to its mean end, once for every shift [us]"""
    return axes.barh(
        rows * len(shifts),
        [bar.end.mean - bar.start.mean for bar in bars] * len(shifts),
        left=[bar.start.mean + shift for shift in shifts for bar in bars],
        height=BAR_HEIGHT,
        color=colour,
        alpha=alpha,
        label=label,
        zorder=2,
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
        waiting = axes.hlines(
            magnetic_rows,
            [bar.end.mean for bar in conversions],
            [bar.start.mean for bar in magnetic_reads],
            color=CONVERSION,
            linewidth=1,
            label="Result waiting in the sensor",
            zorder=2,
        )
        spi_bars = draw_bars(
            axes, magnetic_rows, magnetic_reads, SPI_READ, f"{run.bus} read"
        )
        adc_bars = draw_bars(
            axes, current_rows, current_reads, ADC_READ, "ADC read: current sampled"
        )

        # The midpoints the lead is computed from, and their means
        (midpoints,) = axes.plot(
            [bar.middle for bar in conversions + current_reads],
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
                conversion_bars,
                other_conversions,
                waiting,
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
