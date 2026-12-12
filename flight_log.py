"""Download a LOG1 or LOG2 flight over USART2 and write a CSV and PNG."""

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

STATES = ("STANDBY", "LAUNCH", "MECO", "ACTUATE", "RETRACT", "DESCENT", "DEPLOYMENT", "LANDED")
LOG3_FIELDS = (*FIELDS[:11], "enc0_deg", "enc1_deg", "enc2_deg", "fin_cmd_deg", *FIELDS[11:])
FORMATS = {
    b"LOG1": (struct.Struct("<I10fI"), 80, FIELDS),
    b"LOG2": (struct.Struct("<I13fI"), 67, (*FIELDS[:4], "gx", "gy", "gz", *FIELDS[4:])),
    b"LOG3": (struct.Struct("<I14fI"), 63, LOG3_FIELDS),
}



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


def parse_dump(source, output):
    """Write the valid prefix to CSV and return (records, dropped).

    A missing or invalid footer raises ValueError after writing that prefix.
    """
    writer = csv.writer(output)
    sequence = ground_records = total_records = 0
    expected_ground = None
    seen_flight = False
    log_magic = None

    while sector := source.read(SECTOR_SIZE):
        if len(sector) != SECTOR_SIZE:
            raise ValueError(f"truncated sector {sequence}")
        if sector == b"\xff" * SECTOR_SIZE:
            break
        magic, kind, flight_id, index, count, info = HEADER.unpack_from(sector)
        if sequence == 0 and magic in FORMATS:
            log_magic = magic
            record_format, max_records, fields = FORMATS[magic]
            writer.writerow(fields)
        if magic != log_magic or flight_id != LOG_START or index != sequence:
            raise ValueError(f"invalid header or sequence in sector {sequence}")
        if kind not in (1, 2, 3, 4) or (sequence == 0) != (kind == 1):
            raise ValueError(f"unexpected block type in sector {sequence}")

        data_block = kind in (2, 3)
        if data_block and not 1 <= count <= max_records:
            raise ValueError(f"invalid record count in sector {sequence}")
        payload_end = HEADER.size + (count * record_format.size if data_block else 0)
        expected_crc, = CRC.unpack_from(sector, payload_end)
        if zlib.crc32(sector[:payload_end]) != expected_crc:
            raise ValueError(f"CRC mismatch in sector {sequence}")

        if kind == 1:
            if count != 0 or info > 3000:
                raise ValueError("invalid prelaunch record count")
            expected_ground = info
        elif kind == 4:
            if count != total_records or ground_records != expected_ground:
                raise ValueError("footer record count does not match the log")
            return total_records, info
        else:
            if kind == 2:
                if seen_flight or ground_records + count > expected_ground:
                    raise ValueError(f"unexpected ground records in sector {sequence}")
                ground_records += count
            else:
                if ground_records != expected_ground:
                    raise ValueError("flight data starts before all ground records")
                seen_flight = True
            phase = "ground" if kind == 2 else "flight"
            records = list(record_format.iter_unpack(sector[HEADER.size:payload_end]))
            if any(row[-1] >= len(STATES) for row in records):
                raise ValueError(f"invalid flight state in sector {sequence}")
            for *values, state in records:
                writer.writerow((*values, STATES[state], phase))
            total_records += count
        sequence += 1

    raise ValueError(f"no valid completion footer; recovered {total_records} records")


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
            with args.input.open("rb") as source, args.output.open(
                "x", encoding="utf-8", newline=""
            ) as output:
                count, dropped = parse_dump(source, output)
            print(f"Verified {count} records. Firmware reports {dropped} dropped.")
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
            with serial.Serial(args.port, args.baud, timeout=1.5, write_timeout=2) as port:
                receive_dump(port, dump)
            dump.seek(0)
            with args.output.open("x", encoding="utf-8", newline="") as output:
                count, dropped = parse_dump(dump, output)
        print(f"Wrote {args.output}. Verified {count} records, with {dropped} dropped by firmware.")
        plot_flight(pd.read_csv(args.output), args.title or default_title(args.output), image, exclusive=True)
        print(f"Wrote {image}")
    except (OSError, ValueError) as error:
        print(f"{error}. Any output already written was preserved.", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
