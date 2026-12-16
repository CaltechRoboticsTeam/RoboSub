"""
Log the ADS1115 CSV stream from the Arduino sketch (ads1115_read.ino) to a file.

Install:  pip install pyserial
Usage:    python Log_Data.py COM3                 (Windows)
          python Log_Data.py /dev/ttyACM0         (Linux)
          python Log_Data.py /dev/cu.usbmodem101 (macOS)
          python Log_Data.py COM3 -o data.csv -d 60   (60 seconds, custom file)

Each row is written as: timestamp_iso, elapsed_s, <the 8 fields from the Arduino>
"""

import argparse
import csv
import time
from datetime import datetime

import serial

ARDUINO_FIELDS = [
    "ch0_raw", "ch0_V", "ch1_raw", "ch1_V",
    "ch2_raw", "ch2_V", "ch3_raw", "ch3_V",
]


def parse_line(line):
    """Return a list of numeric strings (any count >= 1), or None if not a data row."""
    parts = line.strip().split(",")
    if not parts or parts == [""]:
        return None
    try:
        for p in parts:
            float(p)
    except ValueError:
        return None
    return parts


def save_serial_to_csv(port, baud=115200, outfile=None, duration=None):
    """
    Read lines from `port` and append valid data rows to a CSV file.

    port     : serial port name, e.g. "COM3" or "/dev/ttyACM0"
    baud     : must match Serial.begin() in the sketch
    outfile  : output path; defaults to ads1115_YYYYmmdd_HHMMSS.csv
    duration : seconds to record; None = run until Ctrl+C
    Returns the output path.
    """
    if outfile is None:
        outfile = datetime.now().strftime("ads1115_%Y%m%d_%H%M%S.csv")

    rows = 0
    with serial.Serial(port, baud, timeout=1) as ser, \
            open(outfile, "w", newline="") as f:
        # Opening the port toggles DTR and resets the Uno; wait for it to boot.
        time.sleep(2)
        ser.reset_input_buffer()

        writer = csv.writer(f)
        ncols = None  # set from the first valid data row; header written then

        start = time.monotonic()
        warned = False
        print(f"Logging {port} @ {baud} baud -> {outfile} (Ctrl+C to stop)")
        try:
            while duration is None or time.monotonic() - start < duration:
                raw = ser.readline()
                if not raw:
                    # read timeout, nothing arrived
                    if rows == 0 and not warned and time.monotonic() - start > 5:
                        print("WARNING: no bytes received in 5 s. Check the port, "
                              "baud rate (115200), and that the sketch is uploaded "
                              "and the Serial Monitor is closed.")
                        warned = True
                    continue
                text = raw.decode("utf-8", errors="ignore")
                fields = parse_line(text)
                if fields is None:
                    # banner, header, error message, or a partial line
                    print(f"[not a data row] {text.strip()!r}")
                    continue
                if ncols is None:
                    ncols = len(fields)
                    if ncols == len(ARDUINO_FIELDS):
                        names = ARDUINO_FIELDS
                    else:
                        names = [f"voltage{i + 1}" for i in range(ncols)]
                    writer.writerow(["timestamp", "elapsed_s"] + names)
                elif len(fields) != ncols:
                    print(f"[field count {len(fields)} != {ncols}, skipped] {text.strip()!r}")
                    continue
                elapsed = time.monotonic() - start
                writer.writerow(
                    [datetime.now().isoformat(timespec="milliseconds"),
                     f"{elapsed:.3f}"] + fields
                )
                print([datetime.now().isoformat(timespec="milliseconds"),f"{elapsed:.3f}"] + fields)
                rows += 1
                if rows % 20 == 0:
                    f.flush()
        except KeyboardInterrupt:
            pass

    print(f"Saved {rows} rows to {outfile}")
    return outfile


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port")
    ap.add_argument("-b", "--baud", type=int, default=115200)
    ap.add_argument("-o", "--outfile")
    ap.add_argument("-d", "--duration", type=float,
                    help="seconds to record (default: until Ctrl+C)")
    args = ap.parse_args()
    save_serial_to_csv(args.port, args.baud, args.outfile, args.duration)
