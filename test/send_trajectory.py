#!/usr/bin/env python3
"""Replay recorded IMU data over UART at 100 Hz. Requires: pip install pyserial."""

import argparse
import csv
import math
from pathlib import Path
import struct
import time


def vn_crc16(data):
    crc = 0
    for byte in data:
        crc = ((crc >> 8) | (crc << 8)) & 0xFFFF
        crc ^= byte
        crc ^= (crc & 0xFF) >> 4
        crc ^= (crc << 12) & 0xFFFF
        crc ^= ((crc & 0xFF) << 5) & 0xFFFF
    return crc & 0xFFFF


def build_packet(yaw, pitch, roll, gx, gy, gz,
                 ax, ay, az, pressure):

    packet = bytearray(48)

    packet[:6] = b"\xfa\x05\x28\x01\x20\x00"

    struct.pack_into(
        "<10f", packet, 6,
        yaw, pitch, roll,
        gx, gy, gz,
        ax, ay, az,
        pressure
    )

    crc = vn_crc16(packet[1:46])
    struct.pack_into(">H", packet, 46, crc)

    return bytes(packet)


def load_packets(path):
    packets = []
    fields = (
        "yaw", "pitch", "roll",
        "gx", "gy", "gz",
        "ax", "ay", "az",
        "pressure"
    )

    with path.open(newline="", encoding="utf-8-sig") as source:
        reader = csv.DictReader(source)

        if not set(fields).issubset(reader.fieldnames or []):
            raise ValueError(
                f"CSV needs the following columns: {', '.join(fields)}"
            )

        for row in reader:
            try:
                values = [float(row[field]) for field in fields]

                if not all(map(math.isfinite, values)):
                    raise ValueError("Non-finite value")

                packets.append(build_packet(*values))

            except (ValueError, TypeError, OverflowError, struct.error) as exc:
                raise ValueError(f"CSV line {reader.line_num}: {exc}") from exc

    if not packets:
        raise ValueError("CSV contains no data rows")

    return packets


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="For example /dev/ttyACM0 or COM5")
    parser.add_argument("--csv", type=Path,
                        default=Path(__file__).resolve().with_name("trajectory.csv"))
    parser.add_argument("--baud", type=int, default=1000000)
    parser.add_argument("--layout", choices=("requested", "repo", "flight"),
                        default="flight",
                        help="requested: pasted C++; repo: HIL bridge; flight: flight-logic-fw")
    args = parser.parse_args()

    try:
        packets = load_packets(args.csv)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))

    try:
        import serial
    except ImportError:
        parser.error("Install pyserial with: python -m pip install pyserial")

    sent = 0
    overruns = 0

    try:
        with serial.Serial(args.port, args.baud, bytesize=8, parity="N",
                           stopbits=1, timeout=0, write_timeout=1,
                           xonxoff=False, rtscts=False, dsrdtr=False) as uart:

            time.sleep(1.0)

            print(f"Sending {len(packets)} rows at 100 Hz, "f"{args.baud} baud")

            period = 0.01
            started = time.perf_counter()
            deadline = started

            for packet in packets:
                while True:
                    remaining = deadline - time.perf_counter()
                    if remaining <= 0:
                        break
                    time.sleep(remaining)

                now = time.perf_counter()

                if now - deadline >= period:
                    overruns += 1
                    deadline = now

                if uart.write(packet) != len(packet):
                    raise OSError("Incomplete serial write")

                sent += 1
                deadline += period

            uart.flush()
            elapsed = time.perf_counter() - started

            print(f"Done: {sent} packets in {elapsed:.3f} s; "
                  f"missed-period events: {overruns}")

    except KeyboardInterrupt:
        print(f"\nStopped after {sent} packets.")

    except (serial.SerialException, OSError) as exc:
        parser.exit(1, f"Serial error after {sent} packets: {exc}\n")


if __name__ == "__main__":
    main()