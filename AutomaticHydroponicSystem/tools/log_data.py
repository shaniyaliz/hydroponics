#!/usr/bin/env python3
"""Save the board's measurements to a CSV file automatically.

The firmware prints one line per measurement cycle, either
    DATA,<seconds since boot>,<temp C>,<TDS ppm>,<pH>      (normal operation)
    TDSDATA,<seconds since boot>,<temp C>,<TDS ppm>         (TDS_MIX_TEST)
This script reads the board's serial port, shows every line it prints (like
the monitor), and appends each DATA line to a CSV as soon as it arrives, with
the laptop's date and time added. Stop it with Ctrl+C; the file is already saved.

    python3 tools/log_data.py                      # finds the board, writes data_<date>.csv
    python3 tools/log_data.py -p /dev/cu.usbmodem1101 -o run1.csv

Close `idf.py monitor` first: only one program can use the port at a time.
Running it again with the same -o file adds to the end of that file.
"""
import argparse
import glob
import os
import re
import sys
import time
from datetime import datetime

import serial  # pyserial (already installed with ESP-IDF)

ANSI = re.compile(r"\x1b\[[0-9;]*m")
# Line tag -> (number of values, CSV header). TDSDATA first: "DATA," is inside it.
FORMATS = [
    ("TDSDATA,", 3, "datetime,board_time_s,temp_C,tds_ppm\n"),
    ("DATA,", 4, "datetime,board_time_s,temp_C,tds_ppm,pH\n"),
]


def find_port():
    ports = sorted(glob.glob("/dev/cu.usbmodem*") + glob.glob("/dev/cu.usbserial*"))
    if not ports:
        sys.exit("No board found. Plug it in, or give the port with -p.")
    return ports[0]


def open_port(port, baud):
    s = serial.Serial()
    s.port = port
    s.baudrate = baud
    s.timeout = 1
    # Keep DTR/RTS low so opening the port doesn't reset the ESP32 into download mode.
    s.dtr = False
    s.rts = False
    s.open()
    return s


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-p", "--port", help="serial port (default: first /dev/cu.usbmodem*)")
    ap.add_argument("-b", "--baud", type=int, default=115200)
    ap.add_argument("-o", "--out", help="CSV file (default: data_<date>_<time>.csv)")
    args = ap.parse_args()

    port = args.port or find_port()
    out = args.out or datetime.now().strftime("data_%Y-%m-%d_%H%M%S.csv")
    need_header = not os.path.exists(out) or os.path.getsize(out) == 0

    with open(out, "a", newline="") as f:
        print(f"Logging {port} -> {os.path.abspath(out)}  (Ctrl+C to stop)")
        rows = 0
        ser = None
        try:
            while True:
                if ser is None:
                    try:
                        ser = open_port(port, args.baud)
                    except serial.SerialException:
                        time.sleep(2)  # board unplugged or resetting: keep retrying
                        continue
                try:
                    raw = ser.readline()
                except serial.SerialException:
                    print("-- port lost, reconnecting --")
                    ser.close()
                    ser = None
                    continue
                if not raw:
                    continue
                line = ANSI.sub("", raw.decode("utf-8", "replace")).strip()
                print(line)
                for tag, n, header in FORMATS:
                    i = line.find(tag)
                    if i >= 0:
                        break
                else:
                    continue
                fields = line[i + len(tag):].split(",")
                if len(fields) != n:
                    continue
                if need_header:  # header matches the first kind of data line seen
                    f.write(header)
                    need_header = False
                f.write(datetime.now().isoformat(timespec="seconds") + "," + ",".join(fields) + "\n")
                f.flush()
                rows += 1
                print(f"-- saved row {rows} to {out} --")
        except KeyboardInterrupt:
            print(f"\nStopped. {rows} rows saved to {os.path.abspath(out)}")
        finally:
            if ser is not None:
                ser.close()


if __name__ == "__main__":
    main()
