#!/usr/bin/env python3
"""
Read UART data on a Raspberry Pi and append it to a CSV log.

Default Pi UART device:
  /dev/serial0

Example:
  ./pi_uart_csv_logger.py --port /dev/serial0 --baud 115200
"""

import argparse
import csv
import os
import select
import signal
import sys
import time
import termios
import tty
from datetime import datetime, timezone


running = True


BAUD_RATES = {
    9600: termios.B9600,
    19200: termios.B19200,
    38400: termios.B38400,
    57600: termios.B57600,
    115200: termios.B115200,
    230400: termios.B230400,
}


def handle_stop(_signum, _frame):
    global running
    running = False


def utc_iso_now():
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


def open_csv(path):
    parent = os.path.dirname(os.path.abspath(path))
    os.makedirs(parent, exist_ok=True)

    exists = os.path.exists(path) and os.path.getsize(path) > 0
    f = open(path, "a", newline="", buffering=1)
    writer = csv.writer(f)

    if not exists:
        writer.writerow([
            "utc_time",
            "unix_time_s",
            "monotonic_ms",
            "rx_bytes",
            "raw_text",
            "raw_hex",
        ])
        f.flush()

    return f, writer


def default_output_path(log_root):
    run_name = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    return os.path.join(log_root, run_name, "airbrake_uart_log.csv")


def decode_text(data):
    text = data.decode("utf-8", errors="replace")
    return text.rstrip("\r\n")


def open_uart(path, baud):
    if baud not in BAUD_RATES:
        supported = ", ".join(str(rate) for rate in sorted(BAUD_RATES))
        raise ValueError(f"unsupported baud {baud}; supported: {supported}")

    fd = os.open(path, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)

    attrs = termios.tcgetattr(fd)
    tty.setraw(fd)
    attrs = termios.tcgetattr(fd)

    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = termios.CLOCAL | termios.CREAD | termios.CS8
    attrs[3] = 0
    attrs[4] = BAUD_RATES[baud]
    attrs[5] = BAUD_RATES[baud]
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0

    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    return fd


def main():
    parser = argparse.ArgumentParser(description="Log Raspberry Pi UART data to CSV.")
    parser.add_argument("--port", default="/dev/serial0", help="UART device path")
    parser.add_argument("--baud", type=int, default=115200, help="UART baud rate")
    parser.add_argument(
        "--log-root",
        default="airbrake_logs",
        help="Root folder for timestamped log folders when --out is not set",
    )
    parser.add_argument(
        "--out",
        default=None,
        help="Exact CSV output path; disables automatic timestamped folder naming",
    )
    parser.add_argument("--timeout", type=float, default=1.0, help="Serial read timeout in seconds")
    parser.add_argument(
        "--flush-every",
        type=int,
        default=1,
        help="Flush CSV after this many received rows",
    )
    args = parser.parse_args()

    signal.signal(signal.SIGINT, handle_stop)
    signal.signal(signal.SIGTERM, handle_stop)

    output_path = args.out if args.out else default_output_path(args.log_root)

    try:
        uart_fd = open_uart(args.port, args.baud)
    except (OSError, ValueError) as exc:
        print(f"Failed to open {args.port}: {exc}", file=sys.stderr)
        return 1

    csv_file, writer = open_csv(output_path)
    rows_since_flush = 0
    start_mono = time.monotonic()
    rx_buffer = bytearray()

    print(f"Logging {args.port} at {args.baud} baud to {output_path}")
    print("Press Ctrl-C to stop.")

    try:
        while running:
            readable, _, _ = select.select([uart_fd], [], [], args.timeout)
            if not readable:
                continue

            try:
                chunk = os.read(uart_fd, 4096)
            except BlockingIOError:
                continue

            if not chunk:
                continue

            rx_buffer.extend(chunk)

            while b"\n" in rx_buffer:
                line, _, rest = rx_buffer.partition(b"\n")
                rx_buffer = bytearray(rest)
                data = bytes(line) + b"\n"

                monotonic_ms = int((time.monotonic() - start_mono) * 1000)
                writer.writerow([
                    utc_iso_now(),
                    f"{time.time():.3f}",
                    monotonic_ms,
                    len(data),
                    decode_text(data),
                    data.hex(),
                ])

                rows_since_flush += 1
                if rows_since_flush >= args.flush_every:
                    csv_file.flush()
                    os.fsync(csv_file.fileno())
                    rows_since_flush = 0

        if rx_buffer:
            monotonic_ms = int((time.monotonic() - start_mono) * 1000)
            data = bytes(rx_buffer)
            writer.writerow([
                utc_iso_now(),
                f"{time.time():.3f}",
                monotonic_ms,
                len(data),
                decode_text(data),
                data.hex(),
            ])

    finally:
        csv_file.flush()
        os.fsync(csv_file.fileno())
        csv_file.close()
        os.close(uart_fd)
        print("\nLogger stopped.")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
