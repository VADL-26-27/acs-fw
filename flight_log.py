"""Download a LOG1, LOG2, LOG3, or LOG4 flight over USART2 and write a CSV and PNG."""

import argparse
import csv
from pathlib import Path
import struct
import sys
import tempfile
import time
import zlib


SECTOR_SIZE = 4096
LOG_START = 0x1000
LOG_SECTORS = (32 * 1024 * 1024 - LOG_START) // SECTOR_SIZE
HEADER = struct.Struct("<4s5I")
CRC = struct.Struct("<I")
FIELDS = (
    "timestamp_ms", "yaw", "pitch", "roll", "ax", "ay", "az", "pressure",
    "altitude", "velocity", "acceleration", "flight_state", "phase",
)
ACS_MEASUREMENT_FIELDS = (
    "acs_t",
    "acs_h",
    "acs_v",
    "acs_p",
    "acs_delta_s",
    "acs_c",
)

ACS_OUTPUT_FIELDS = (
    "acs_d_cmd",
    "acs_apo_pred",
    "acs_ok",
    "acs_fault",
)

ACS_INFO_FIELDS = (
    "acs_mode",
    "acs_info_ok",
    "acs_cost",
    "acs_iters",
    "acs_apo_stowed",
    "acs_apo_full",
    "acs_s",
    "acs_z1",
    "acs_z2",
    "acs_z3",
    "acs_z4",
    "acs_z5",
    "acs_z6",
    "acs_lambda",
    "acs_fails",
    "acs_info_fault",
)

STATES = ("STANDBY", "LAUNCH", "MECO", "DESCENT", "DEPLOYMENT", "LANDED")

IMU_FIELDS = (
    *FIELDS[:4],
    "gx", "gy", "gz",
    *FIELDS[4:],
)

ACS_FIELDS = (
    "timestamp_ms",
    *ACS_MEASUREMENT_FIELDS,
    *ACS_OUTPUT_FIELDS,
    *ACS_INFO_FIELDS,
)

ACS_FORMAT = struct.Struct("<I8dBBIBdI10dIB")

ACS_MAX_RECORDS = (
    SECTOR_SIZE - HEADER.size - CRC.size
) // ACS_FORMAT.size

ACS_FIELDS_V4 = (
    "timestamp_ms",
    "acs_t",
    "acs_h",
    "acs_v",
    "acs_p",
    "acs_accel",
    "acs_delta_s",
    "acs_motor_cutoff",
    "acs_measurement_fault",
    "acs_d_cmd",
    "acs_apo_pred",
    "acs_ok",
    "acs_fault",
    "acs_mode",
    "acs_info_ok",
    "acs_info_fault",
)

ACS_FORMAT_V4 = struct.Struct("<I6fBB2fBBIBB")

ACS_MAX_RECORDS_V4 = (
    SECTOR_SIZE - HEADER.size - CRC.size
) // ACS_FORMAT_V4.size

assert ACS_FORMAT_V4.size == 46

ACS_FORMATS = {
    b"LOG3": (
        ACS_FORMAT,
        ACS_MAX_RECORDS,
        ACS_FIELDS,
    ),
    b"LOG4": (
        ACS_FORMAT_V4,
        ACS_MAX_RECORDS_V4,
        ACS_FIELDS_V4,
    ),
}

FORMATS = {
    b"LOG1": (struct.Struct("<I10fI"), 80, FIELDS),
    b"LOG2": (struct.Struct("<I13fI"), 67, IMU_FIELDS),
    b"LOG3": (struct.Struct("<I13fI"), 67, IMU_FIELDS),
    b"LOG4": (struct.Struct("<I13fI"), 67, IMU_FIELDS),
}

BLOCK_HEADER = 1
BLOCK_GROUND = 2
BLOCK_FLIGHT = 3
BLOCK_FOOTER = 4
BLOCK_ACS = 5



def receive_dump(port, output):
    port.reset_input_buffer()
    port.write(b"LOG DUMP\n")
    banner = b"\r\nLOG DUMP 1\r\n"
    refused = b"\r\nLOG DUMP REFUSED\r\n"
    tail = b""
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        tail = (tail + port.read(1))[-len(refused):]
        if tail.endswith(refused):
            raise ValueError("board refused LOG DUMP; check LOG STATUS on the ground")
        if tail.endswith(banner):
            break
    else:
        raise ValueError("timed out waiting for LOG DUMP response")

    sectors = 0
    while True:
        tag = port.read(1)
        if tag == b"E":
            return sectors
        if tag == b"X":
            raise ValueError("board reported a flash read error")
        if tag != b"D" or sectors == LOG_SECTORS:
            raise ValueError(f"invalid or missing frame tag after {sectors} sectors")
        data = port.read(SECTOR_SIZE)
        if len(data) != SECTOR_SIZE:
            raise ValueError(f"serial timeout in sector {sectors}")
        output.write(data)
        sectors += 1


def parse_dump(source, output, acs_output=None):
    """Decode IMU and ACS records into separate CSV streams."""

    writer = csv.writer(output)
    acs_writer = csv.writer(acs_output) if acs_output is not None else None

    sequence = 0
    ground_records = 0
    imu_records = 0
    acs_records = 0

    expected_ground = None
    seen_flight = False
    log_magic = None

    while sector := source.read(SECTOR_SIZE):

        if len(sector) != SECTOR_SIZE:
            raise ValueError(f"truncated sector {sequence}")

        if sector == b"\xff" * SECTOR_SIZE:
            break

        magic, kind, flight_id, index, count, info = (
            HEADER.unpack_from(sector)
        )

        if sequence == 0 and magic in FORMATS:
            log_magic = magic
            imu_format, imu_max_records, fields = FORMATS[magic]

            writer.writerow(fields)

            if magic in ACS_FORMATS:
                if acs_writer is None:
                    raise ValueError(
                        f"{magic.decode()} requires an ACS output stream"
                    )

                acs_format, acs_max_records, acs_fields = ACS_FORMATS[magic]

                acs_writer.writerow(acs_fields)

        if (
            magic != log_magic
            or flight_id != LOG_START
            or index != sequence
        ):
            raise ValueError(
                f"invalid header or sequence in sector {sequence}"
            )

        valid_kinds = (
            BLOCK_HEADER,
            BLOCK_GROUND,
            BLOCK_FLIGHT,
            BLOCK_FOOTER,
        )

        if log_magic in ACS_FORMATS:
            valid_kinds += (BLOCK_ACS,)

        if (
            kind not in valid_kinds
            or (sequence == 0) != (kind == BLOCK_HEADER)
        ):
            raise ValueError(
                f"unexpected block type in sector {sequence}"
            )

        # Select the record format for this sector.
        if kind == BLOCK_ACS:
            record_format = acs_format
            max_records = acs_max_records
        else:
            record_format = imu_format
            max_records = imu_max_records

        data_block = kind in (
            BLOCK_GROUND,
            BLOCK_FLIGHT,
            BLOCK_ACS,
        )

        if data_block and not 1 <= count <= max_records:
            raise ValueError(
                f"invalid record count in sector {sequence}"
            )

        payload_end = HEADER.size + (
            count * record_format.size if data_block else 0
        )

        expected_crc, = CRC.unpack_from(sector, payload_end)

        if zlib.crc32(sector[:payload_end]) != expected_crc:
            raise ValueError(f"CRC mismatch in sector {sequence}")

        # Header
        if kind == BLOCK_HEADER:
            if count != 0 or info > 3000:
                raise ValueError("invalid prelaunch record count")

            expected_ground = info

        # Footer
        elif kind == BLOCK_FOOTER:
            total_records = imu_records + acs_records

            if (
                count != total_records
                or ground_records != expected_ground
            ):
                raise ValueError(
                    "footer record count does not match the log"
                )

            return imu_records, acs_records, info

        # ACS data
        elif kind == BLOCK_ACS:
            if ground_records != expected_ground:
                raise ValueError(
                    "ACS data starts before all ground records"
                )

            seen_flight = True

            for row in acs_format.iter_unpack(
                sector[HEADER.size:payload_end]
            ):
                acs_writer.writerow(row)

            acs_records += count

        # IMU data
        else:
            if kind == BLOCK_GROUND:
                if (
                    seen_flight
                    or ground_records + count > expected_ground
                ):
                    raise ValueError(
                        f"unexpected ground records in sector {sequence}"
                    )

                ground_records += count

            else:
                if ground_records != expected_ground:
                    raise ValueError(
                        "flight data starts before all ground records"
                    )

                seen_flight = True

            phase = "ground" if kind == BLOCK_GROUND else "flight"

            records = list(
                imu_format.iter_unpack(
                    sector[HEADER.size:payload_end]
                )
            )

            if any(row[-1] >= len(STATES) for row in records):
                raise ValueError(
                    f"invalid flight state in sector {sequence}"
                )

            for *values, state in records:
                writer.writerow((*values, STATES[state], phase))

            imu_records += count

        sequence += 1

    raise ValueError(
        f"no valid completion footer; recovered "
        f"{imu_records} IMU records and {acs_records} ACS records"
    )

def parse_to_csv(source, output_path):
    """Create the appropriate CSV files for the log version."""

    acs_path = output_path.with_name(
        f"{output_path.stem}_acs.csv"
    )

    # Determine the log version without consuming the header.
    magic = source.read(4)
    source.seek(0)

    if magic in ACS_FORMATS:
        for path in (output_path, acs_path):
            if path.exists() or path.is_symlink():
                raise FileExistsError(f"{path} already exists")

        with output_path.open(
            "x", encoding="utf-8", newline=""
        ) as output, acs_path.open(
            "x", encoding="utf-8", newline=""
        ) as acs_output:

            result = parse_dump(source, output, acs_output)

        print(f"Wrote {acs_path}")

    else:
        with output_path.open(
            "x", encoding="utf-8", newline=""
        ) as output:

            result = parse_dump(source, output)

    imu_records, acs_records, dropped = result

    print(f"Wrote {output_path}")
    print(f"IMU records: {imu_records}")
    print(f"ACS records: {acs_records}")
    print(f"Dropped records: {dropped}")

    if acs_records > 1:
        print_acs_timing(acs_path)

    return result

def print_acs_timing(path):
    with path.open("r", encoding="utf-8", newline="") as source:
        timestamps = [
            int(row["timestamp_ms"])
            for row in csv.DictReader(source)
        ]

    if len(timestamps) < 2:
        return

    periods = [
        (b - a) & 0xFFFFFFFF
        for a, b in zip(timestamps, timestamps[1:])
    ]

    mean_period = sum(periods) / len(periods)

    print("\nACS control loop timing:")
    print(f"  Target frequency: 20 Hz")
    print(f"  Target period:    50 ms")

    if mean_period > 0:
        print(f"  Measured rate:    {1000.0 / mean_period:.3f} Hz")
    else:
        print("  Measured rate:    undefined")

    print(f"  Mean period:      {mean_period:.3f} ms")
    print(f"  Minimum period:   {min(periods)} ms")
    print(f"  Maximum period:   {max(periods)} ms")
    print(f"  Periods > 50 ms:  {sum(p > 50 for p in periods)}")
    print(f"  Periods < 50 ms:  {sum(p < 50 for p in periods)}")

def run_dump_command(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    download = commands.add_parser("download", help="save the raw serial dump")
    download.add_argument("port", help="serial port, e.g. COM12")
    download.add_argument("output", type=Path, help="new .bin output file")
    download.add_argument("--baud", type=int, choices=(1000000, 500000), default=1000000)
    parse = commands.add_parser("parse", help="decode and verify a saved dump")
    parse.add_argument("input", type=Path)
    parse.add_argument("output", type=Path, help="new .csv output file")
    args = parser.parse_args(argv)

    try:
        if args.command == "download":
            try:
                import serial
            except ImportError:
                parser.error("download requires pyserial (python -m pip install pyserial)")
            with serial.Serial(args.port, args.baud, timeout=1.5, write_timeout=2) as port:
                with args.output.open("xb") as output:
                    sectors = receive_dump(port, output)
            print(f"Saved {sectors} sectors to {args.output}. Run parse to verify the log.")
        else:
            with args.input.open("rb") as source:
                parse_to_csv(source, args.output)
    except (OSError, ValueError) as error:
        print(f"{error}. Any output already written was preserved.", file=sys.stderr)
        return 1
    return 0


def main():
    argv = sys.argv[1:]
    if argv and argv[0] in ("download", "parse"):
        return run_dump_command(argv)

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="serial port, e.g. COM14")
    parser.add_argument("output", type=Path, help="new CSV path; the PNG uses the same stem")
    parser.add_argument("--baud", type=int, choices=(1000000, 500000), default=1000000)
    parser.add_argument("--title", help="chart title (default: based on the CSV name)")
    args = parser.parse_args(argv)
    if args.output.suffix.lower() != ".csv":
        parser.error("output must have a .csv extension")

    try:
        import pandas as pd
        import serial
        from plot_flight import default_title, plot_flight
    except ImportError as error:
        parser.error(f"{error}. Install dependencies with python -m pip install pyserial matplotlib pandas")

    image = args.output.with_suffix(".png")
    try:
        for path in (args.output, image):
            if path.exists() or path.is_symlink():
                raise FileExistsError(f"{path} already exists")
        with tempfile.TemporaryFile() as dump:
            with serial.Serial(
                args.port, args.baud, timeout=1.5, write_timeout=2
            ) as port:
                receive_dump(port, dump)

            dump.seek(0)

            parse_to_csv(dump, args.output)
        plot_flight(pd.read_csv(args.output), args.title or default_title(args.output), image, exclusive=True)
        print(f"Wrote {image}")
    except (OSError, ValueError) as error:
        print(f"{error}. Any output already written was preserved.", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
