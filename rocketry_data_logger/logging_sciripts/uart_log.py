#!/usr/bin/env python3
"""
uart_log.py

Reads UART data arriving on GPIO15 (RXD, physical pin 10) via /dev/serial0
and logs each line with a timestamp to a CSV file on the SD card.

The CSV filename is generated from the date/time the script starts,
e.g. uart_log_2026-08-22_14-30-05.csv

NO EXTERNAL DEPENDENCIES — uses only Python's standard library (termios,
os, fcntl) to configure and read the serial port directly. No internet
or pip install required, works fully offline out of the box on any
Raspberry Pi OS image.

Assumes:
    - dtoverlay=disable-bt is set in config.txt (so /dev/serial0 maps to
      the full PL011 UART on GPIO14/15, not the flaky mini-UART)
    - hciuart service disabled: sudo systemctl disable hciuart
"""

import csv
import os
import time
import termios
import fcntl
from datetime import datetime

# ---- Config ----
SERIAL_PORT = "/dev/serial0"
BAUD_RATE = termios.B9600   # change to match your device, e.g. termios.B115200
LOG_DIR = "/home/pi/uart_logs"
# ----------------

# Map of common baud rates to termios constants, in case you want to
# change BAUD_RATE above using a plain number instead.
BAUD_MAP = {
    9600: termios.B9600,
    19200: termios.B19200,
    38400: termios.B38400,
    57600: termios.B57600,
    115200: termios.B115200,
}


def open_serial_port(port):
    """Open and configure the serial port using termios directly (no pyserial)."""
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY)

    attrs = termios.tcgetattr(fd)
    # attrs = [iflag, oflag, cflag, lflag, ispeed, ospeed, cc]
    attrs[4] = BAUD_RATE  # input speed
    attrs[5] = BAUD_RATE  # output speed

    # cflag: 8 data bits, no parity, 1 stop bit, enable receiver, ignore modem lines
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL

    # iflag/oflag/lflag: raw mode, no processing of input/output
    attrs[0] = 0
    attrs[1] = 0
    attrs[3] = 0

    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    return fd


def main():
    os.makedirs(LOG_DIR, exist_ok=True)

    start_time = datetime.now()
    filename = start_time.strftime("uart_log_%Y-%m-%d_%H-%M-%S.csv")
    filepath = os.path.join(LOG_DIR, filename)

    print(f"Logging UART data to: {filepath}")
    print(f"Port: {SERIAL_PORT}")

    # Retry loop in case the serial port isn't ready yet at boot
    fd = None
    while fd is None:
        try:
            fd = open_serial_port(SERIAL_PORT)
        except OSError as e:
            print(f"Waiting for {SERIAL_PORT}... ({e})")
            time.sleep(2)

    with open(filepath, "a", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["timestamp", "data"])  # header
        f.flush()

        buffer = b""
        while True:
            try:
                chunk = os.read(fd, 256)
                if chunk:
                    buffer += chunk
                    while b"\n" in buffer:
                        raw_line, buffer = buffer.split(b"\n", 1)
                        line = raw_line.decode("utf-8", errors="ignore").strip()
                        if line:
                            timestamp = datetime.now().isoformat()
                            writer.writerow([timestamp, line])
                            f.flush()             # push from Python buffer
                            os.fsync(f.fileno())   # force actual write to SD card
                            print(f"{timestamp}: {line}")
            except OSError as e:
                print(f"Serial error: {e} — retrying...")
                time.sleep(2)
                try:
                    os.close(fd)
                except OSError:
                    pass
                fd = None
                while fd is None:
                    try:
                        fd = open_serial_port(SERIAL_PORT)
                    except OSError:
                        time.sleep(2)
            except KeyboardInterrupt:
                print("Stopped by user.")
                break

if __name__ == "__main__":
    main()
