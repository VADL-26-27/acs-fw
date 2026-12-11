"""Read encoder 0 from a dedicated USART2 stream. Start before resetting the board."""

import argparse
import struct

import serial


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="serial device, e.g. /dev/cu.usbmodem11203")
    args = parser.parse_args()
    angle = struct.Struct("<f")
    try:
        with serial.Serial(args.port, baudrate=1_000_000, timeout=None) as port:
            print("encoder_0_deg", flush=True)
            while True:
                # Blocking read collects all four bytes, even across USB transfers.
                degrees, = angle.unpack(port.read(angle.size))
                print(f"{degrees:.6f}", flush=True)
    except KeyboardInterrupt:
        return
    except OSError as exc:
        parser.exit(1, f"Serial error: {exc}\n")


if __name__ == "__main__":
    main()
