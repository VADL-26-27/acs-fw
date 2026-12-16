import argparse
import math
import struct

import serial

NUM_ENCODERS = 3


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("port", help="serial device, e.g. /dev/cu.usbmodem11203")
    args = parser.parse_args()

    angles = struct.Struct(f"<{NUM_ENCODERS}f")

    try:
        with serial.Serial(args.port, baudrate=1_000_000, timeout=None) as port:
            buffer = bytearray(port.read(angles.size))

            while True:
                degrees = angles.unpack(buffer)

                # Synchronize using disconnected encoder 0.
                if not math.isnan(degrees[0]):
                    del buffer[0]
                    buffer.extend(port.read(1))
                    continue

                print(" | ".join(
                    f"ENC{i}: {d:.3f}" for i, d in enumerate(degrees)
                ), flush=True)

                buffer = bytearray(port.read(angles.size))

    except KeyboardInterrupt:
        return
    except OSError as exc:
        parser.exit(1, f"Serial error: {exc}\n")


if __name__ == "__main__":
    main()