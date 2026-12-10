"""Capture results from a benchmark run.

    uv run bench/capture.py <benchmark_name>...
    uv run bench/capture.py 'sample_timing_*'

Talks to the firmware over USB serial, initiates benchmarks, and writes the results to a folder with:
  manifest.json  firmware, Teensy ID, run parameters, etc.
  <table>.csv    results from the benchmark
  report.md      a blank report to fill in afterwards
"""

import argparse
import csv
import fnmatch
import json
import re
import string
import subprocess
import sys
import time
from dataclasses import asdict, dataclass, field
from datetime import UTC, datetime
from pathlib import Path

import serialx
from serialx import Serial, SerialException
from serialx.tools import list_ports

BENCH = Path(__file__).resolve().parent
REPO = BENCH.parent
RESULTS = REPO / "results"
REPORT_TEMPLATE = BENCH / "report_template.md"

# Protocols
PROTOCOL_VERSION = 1  # Reply format this script reads
MANIFEST_VERSION = 1  # Layout of manifest.json

# USB vendor ID of PJRC, the maker of the Teensy
TEENSY_VID = 0x16C0

# Benchmark and table names, which become file names
NAME = re.compile(r"[a-z0-9_]+")

# Names with wildcards, to run every benchmark they match
PATTERN = re.compile(r"[a-z0-9_*?]+")

# Keys every `info` reply must have
INFO_KEYS = ("protocol", "board", "env", "commit", "dirty")

COMMIT_HASH_SHORT = 7


class ProtocolError(Exception):
    """The firmware's reply does not follow the format in bench/README.md."""


@dataclass
class Table:
    columns: list[str]
    rows: list[list[str]] = field(default_factory=list)


@dataclass
class Reply:
    info: dict[str, str] = field(default_factory=dict)
    params: dict[str, str] = field(default_factory=dict)
    tables: dict[str, Table] = field(default_factory=dict)
    error: str | None = None


def parse_reply(lines: list[str]) -> Reply:
    reply = Reply()
    table: Table | None = None  # table whose rows are being read
    header_of: str | None = None  # table whose header is the next line

    for number, line in enumerate(lines, start=1):
        where = f"line {number} ({line!r})"

        if line.startswith("# error"):
            reply.error = line[len("# error") :].strip()
            return reply

        if header_of is not None:
            table = Table(columns=next(csv.reader([line])))
            reply.tables[header_of] = table
            header_of = None
        elif table is not None:
            if line == "# end":
                table = None
            elif line.startswith("#"):
                raise ProtocolError(f"{where}: inside table, before its `# end`")
            else:
                row = next(csv.reader([line]))
                if len(row) != len(table.columns):
                    raise ProtocolError(
                        f"{where}: {len(row)} values, {len(table.columns)} columns"
                    )
                table.rows.append(row)
        elif line == "# done":
            return reply
        elif line.startswith(("# info ", "# param ")):
            kind, _, pair = line[2:].partition(" ")
            key, equals, value = pair.partition("=")
            if not key or not equals:
                raise ProtocolError(f"{where}: expected `# {kind} <key>=<value>`")
            (reply.info if kind == "info" else reply.params)[key] = value
        elif line.startswith("# table "):
            name = line[len("# table ") :]
            if not NAME.fullmatch(name) or name in reply.tables:
                raise ProtocolError(f"{where}: table name invalid or repeated")
            header_of = name
        else:
            raise ProtocolError(f"{where}: not a reply line")

    raise ProtocolError("reply ended without `# done` or `# error`")


def parse_value(text: str) -> bool | int | float | str:
    """Convert a string to its correct type"""
    if text in ("true", "false"):
        return text == "true"
    for convert in (int, float):
        try:
            return convert(text)
        except ValueError:
            pass
    return text


@dataclass
class Teensy:
    port: str
    serial_number: str | None


def find_teensy(device: str | None) -> Teensy:
    """Get the serial port for the Teensy, and its corresponding USB ID"""
    ports = list_ports.comports()

    if device is not None:
        serial_numbers = [port.serial_number for port in ports if port.device == device]
        return Teensy(device, serial_numbers[0] if serial_numbers else None)

    teensies = [port for port in ports if port.vid == TEENSY_VID]
    if len(teensies) != 1:
        found = ", ".join(port.device for port in teensies) or "none"
        sys.exit(f"Expected one Teensy, found {found}. Choose one with --port.")
    return Teensy(teensies[0].device, teensies[0].serial_number)


def drain(serial: Serial) -> None:
    """End any half-sent command, and discard output until no response received for a moment"""
    serial.write(b"\n")

    buf = bytearray(4096)
    while serial.readinto(buf, timeout=0.3):
        pass


def read_reply(port: Serial, timeout_s: float) -> list[str]:
    """Read lines up to `# done` or `# error`, giving up after `timeout_s` without a new line."""
    lines: list[str] = []
    pending = b""
    last_line = time.monotonic()

    while True:
        pending += port.read_until(b"\n")
        if pending.endswith(b"\n"):
            line = pending.decode("ascii", errors="replace").rstrip("\r\n")
            pending = b""
            lines.append(line)
            last_line = time.monotonic()
            if line == "# done" or line.startswith("# error"):
                return lines
        elif time.monotonic() - last_line > timeout_s:
            raise TimeoutError(
                f"no complete line for {timeout_s} s, after {len(lines)} lines"
            )


def command(serial: Serial, text: str, timeout_s: float) -> Reply:
    serial.write(text.encode("ascii") + b"\n")
    return parse_reply(read_reply(serial, timeout_s))


def git(*args: str) -> str:
    return subprocess.run(
        ["git", *args], cwd=REPO, capture_output=True, text=True, check=True
    ).stdout.strip()


def check_build(info: Reply, head: str, allow_dirty: bool) -> None:
    """Exit unless the firmware's build can be traced to a commit."""
    if info.error is not None:
        sys.exit(f"The firmware failed `info`: {info.error}")

    missing = [key for key in INFO_KEYS if key not in info.info]
    if missing:
        sys.exit(
            f"The firmware's `info` lacks {', '.join(missing)}. Is the bench firmware flashed?"
        )

    protocol = info.info["protocol"]
    if protocol != str(PROTOCOL_VERSION):
        sys.exit(
            f"The firmware uses reply format {protocol}, this script reads {PROTOCOL_VERSION}."
        )

    commit = info.info["commit"]
    if info.info["dirty"] != "false" and not allow_dirty:
        sys.exit(
            f"The firmware was built with uncommitted changes (on {commit[:COMMIT_HASH_SHORT]}), so its source might be "
            f"untraceable. Commit and upload new firmware, or pass --allow-dirty."
        )
    if commit != head:
        print(
            f"Warning: the firmware was built from {commit[:COMMIT_HASH_SHORT]}, but HEAD is {head[:COMMIT_HASH_SHORT]}. The run is recorded "
            f"against {commit[:COMMIT_HASH_SHORT]}",
            file=sys.stderr,
        )


def select_benchmarks(patterns: list[str], info: Reply) -> list[str]:
    """Replace a pattern with matching benchmarks"""
    available = info.info.get("benchmarks")
    selected: list[str] = []
    for pattern in patterns:
        if NAME.fullmatch(pattern):
            names = [pattern]
        elif available is None:
            sys.exit(
                f"The firmware does not list its benchmarks, so {pattern!r} can't be matched. Name them in full."
            )
        else:
            names = [
                name
                for name in available.split(",")
                if fnmatch.fnmatchcase(name, pattern)
            ]
            if not names:
                sys.exit(
                    f"No benchmark matches {pattern!r}. The firmware has {available}."
                )
        selected += [name for name in names if name not in selected]
    return selected


@dataclass
class Host:
    commit: str
    dirty: bool


@dataclass
class TableMeta:
    file: str
    columns: list[str]
    rows: int


def encode(o):
    if isinstance(o, datetime):
        return o.isoformat()
    if isinstance(o, Path):
        return str(o)
    raise TypeError(f"Can't serialize {type(o)}")


@dataclass
class Manifest:
    manifest_version: int
    benchmark: str
    captured: datetime
    firmware: dict[str, float | str]
    teensy: Teensy
    host: Host
    params: dict[str, float | str]
    tables: dict[str, TableMeta]


def save_run(
    benchmark: str,
    captured: datetime,
    info: Reply,
    run: Reply,
    teensy: Teensy,
    host: Host,
) -> Path:
    """Write results to a new folder. Returns the path to the folder."""
    firmware = {key: parse_value(value) for key, value in info.info.items()}
    params = {key: parse_value(value) for key, value in run.params.items()}
    commit = info.info["commit"]

    board = info.info["env"].removeprefix("bench_")
    folder = (
        RESULTS
        / board
        / f"{captured:%Y%m%dT%H%M%SZ}_{benchmark}_{commit[:COMMIT_HASH_SHORT]}"
    )
    folder.mkdir(parents=True)  # never overwrite a run

    for name, table in run.tables.items():
        with open(folder / f"{name}.csv", "w", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(table.columns)
            writer.writerows(table.rows)

    manifest = Manifest(
        MANIFEST_VERSION,
        benchmark,
        captured,
        firmware,
        teensy,
        host,
        params,
        {
            name: TableMeta(
                f"{name}.csv",
                table.columns,
                len(table.rows),
            )
            for name, table in run.tables.items()
        },
    )
    manifest_path = folder / "manifest.json"
    manifest_path.write_text(
        json.dumps(asdict(manifest), default=encode, indent=2) + "\n"
    )

    report = string.Template(REPORT_TEMPLATE.read_text()).safe_substitute(
        benchmark=benchmark,
        board=info.info["board"],
        captured=f"{captured:%Y-%m-%d %H:%M} UTC",
        commit=commit,
        state="uncommitted changes" if firmware["dirty"] else "clean",
        teensy=teensy.serial_number or "unknown",
        params=", ".join(f"{key}={value}" for key, value in run.params.items())
        or "none",
        tables=", ".join(
            f"{name}.csv ({len(table.rows)} rows)" for name, table in run.tables.items()
        ),
    )
    (folder / "report.md").write_text(report)

    return folder


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__.split("\n\n")[0],
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        "benchmarks",
        nargs="+",
        metavar="benchmark",
        help="benchmarks to run, by name or by a pattern such as 'sample_timing_*'",
    )
    parser.add_argument(
        "--port",
        help="serial device of the Teensy (defaults to the only Teensy connected)",
    )
    parser.add_argument(
        "--allow-dirty",
        action="store_true",
        help="accept firmware built with uncommitted changes (recorded as 'dirty' in the manifest)",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=10.0,
        help="seconds without a new line before giving up",
    )
    args = parser.parse_args()

    for pattern in args.benchmarks:
        if not PATTERN.fullmatch(pattern):
            parser.error(
                "benchmark names are lowercase letters, digits and _. Patterns also accept * and ?"
            )

    head = git("rev-parse", "HEAD")
    host = Host(
        head,
        git("status", "--porcelain") != "",
    )
    teensy = find_teensy(args.port)

    try:
        with serialx.serial_for_url(teensy.port, baudrate=115200) as serial:
            drain(serial)
            info = command(serial, "info", args.timeout)
            check_build(info, head, args.allow_dirty)

            for benchmark in select_benchmarks(args.benchmarks, info):
                print(f"Running {benchmark} on {info.info['board']} ({teensy.port})")
                captured = datetime.now(UTC)
                run = command(serial, f"run {benchmark}", args.timeout)
                if run.error is not None:
                    sys.exit(f"The benchmark failed: {run.error}")

                folder = save_run(benchmark, captured, info, run, teensy, host)
                rows = sum(len(table.rows) for table in run.tables.values())
                print(
                    f"Saved {rows} rows in {len(run.tables)} table(s) to {folder.relative_to(REPO)}/"
                )
                print(
                    f"Add notes on the run to {(folder / 'report.md').relative_to(REPO)}"
                )
    except SerialException as error:
        sys.exit(f"Can't use {teensy.port}: {error}. Is a serial monitor open?")
    except (ProtocolError, TimeoutError) as error:
        sys.exit(f"Unreadable reply from the firmware: {error}")

    return 0


if __name__ == "__main__":
    sys.exit(main())
