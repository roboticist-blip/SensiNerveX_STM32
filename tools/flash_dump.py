#!/usr/bin/env python3
"""
flash_dump.py — export the node's NOR flash log to CSV over the debug UART.

  pip3 install pyserial
  python3 tools/flash_dump.py --port /dev/ttyUSB1 log  -o log.csv
  python3 tools/flash_dump.py --port /dev/ttyUSB1 data -o features.csv
  python3 tools/flash_dump.py --port /dev/ttyUSB1 imu  -o imu.csv

Version: 2.0.1
"""
import argparse
import sys

import serial

COMMANDS = {"log": b"d", "data": b"D", "imu": b"I"}


def main():
    ap = argparse.ArgumentParser(description="Export SensiNerveX flash log")
    ap.add_argument("region", choices=COMMANDS)
    ap.add_argument("--port", required=True, help="debug UART port (USART2)")
    ap.add_argument("-o", "--output", required=True)
    args = ap.parse_args()

    begin = f"#BEGIN {args.region.upper()} "
    end = f"#END {args.region.upper()} "
    total = rows = 0

    with serial.Serial(args.port, 115200, timeout=5) as ser, open(args.output, "w") as out:
        ser.reset_input_buffer()
        ser.write(COMMANDS[args.region])
        inside = False
        while True:
            raw = ser.readline()
            if not raw:
                sys.exit("timeout: no data from the node")
            line = raw.decode("ascii", errors="replace").rstrip("\r\n")
            if line.startswith(begin):
                total, inside = int(line.split()[2]), True
            elif inside and line.startswith(end):
                print(f"\n{line[1:]} -> {args.output}")
                return
            elif inside:
                out.write(line + "\n")
                rows += 1
                print(f"\r{max(rows - 1, 0)}/{total}", end="", flush=True)


if __name__ == "__main__":
    main()
