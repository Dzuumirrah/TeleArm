#!/usr/bin/env python3
"""
Live IMU angle monitor over serial.

Expected serial line (CSV, 8 fields):
timestamp_ms,imu1_x,imu1_y,imu1_z,imu2_x,imu2_y,imu2_z,status_code

Example:
164583,-5.5,0.9,0.5,-20.0,70.0,65.5,13

Install:
    python -m pip install pyserial matplotlib

Run:
    python imu_serial_monitor.py --port COM5 --baud 115200
Linux example:
    python imu_serial_monitor.py --port /dev/ttyUSB0 --baud 115200

If your ESP32 sends a header line, it will be ignored automatically.
"""

import argparse
import csv
import sys
import threading
import time
from collections import deque

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.lines import Line2D
import serial
from serial import SerialException


WINDOW_SECONDS = 15.0
MAX_POINTS = 2000

# Expected order after timestamp:
# IMU1 X, IMU1 Y, IMU1 Z, IMU2 X, IMU2 Y, IMU2 Z, status
FIELDS = (
    "timestamp_ms",
    "imu1_x",
    "imu1_y",
    "imu1_z",
    "imu2_x",
    "imu2_y",
    "imu2_z",
    "status",
)


class SerialReader:
    def __init__(self, port, baud, timeout=1.0):
        self.port = port
        self.baud = baud
        self.timeout = timeout
        self.ser = None
        self.lock = threading.Lock()
        self.running = False
        self.thread = None
        self.rows = deque(maxlen=MAX_POINTS)
        self.last_error = None
        self.valid_count = 0
        self.invalid_count = 0
        self.last_status = None

    def start(self):
        self.ser = serial.Serial(self.port, self.baud, timeout=self.timeout)
        # Many ESP32 boards reset when the serial port is opened.
        time.sleep(2.0)
        self.ser.reset_input_buffer()
        self.running = True
        self.thread = threading.Thread(target=self._read_loop, daemon=True)
        self.thread.start()

    def _read_loop(self):
        while self.running:
            try:
                raw = self.ser.readline()
                if not raw:
                    continue

                line = raw.decode("utf-8", errors="replace").strip()
                if not line:
                    continue

                # Accept optional surrounding whitespace and CSV values.
                values = next(csv.reader([line]))
                if len(values) != 8:
                    self.invalid_count += 1
                    continue

                try:
                    timestamp_ms = float(values[0])
                    angles = [float(v) for v in values[1:7]]
                    status = int(float(values[7]))
                except ValueError:
                    # Ignore headers, boot messages, and non-numeric debug text.
                    self.invalid_count += 1
                    continue

                row = {
                    "timestamp_ms": timestamp_ms,
                    "time_s": timestamp_ms / 1000.0,
                    "imu1_x": angles[0],
                    "imu1_y": angles[1],
                    "imu1_z": angles[2],
                    "imu2_x": angles[3],
                    "imu2_y": angles[4],
                    "imu2_z": angles[5],
                    "status": status,
                }

                with self.lock:
                    self.rows.append(row)
                    self.last_status = status
                self.valid_count += 1

            except (SerialException, OSError) as exc:
                self.last_error = str(exc)
                self.running = False
                break

    def snapshot(self):
        with self.lock:
            return list(self.rows), self.last_status

    def close(self):
        self.running = False
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=1.5)
        if self.ser and self.ser.is_open:
            self.ser.close()


def main():
    parser = argparse.ArgumentParser(
        description="Display six calibrated IMU angles received over serial."
    )
    parser.add_argument("--port", required=True, help="Serial port, e.g. COM5")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    parser.add_argument(
        "--window",
        type=float,
        default=WINDOW_SECONDS,
        help=f"Visible time window in seconds (default: {WINDOW_SECONDS:g})",
    )
    parser.add_argument(
        "--ymin", type=float, default=None,
        help="Optional fixed minimum angle on all charts, e.g. -180",
    )
    parser.add_argument(
        "--ymax", type=float, default=None,
        help="Optional fixed maximum angle on all charts, e.g. 180",
    )
    args = parser.parse_args()

    try:
        reader = SerialReader(args.port, args.baud)
        reader.start()
    except (SerialException, OSError) as exc:
        print(f"Could not open serial port {args.port}: {exc}", file=sys.stderr)
        print("Check the port name, USB cable, and whether another program is using it.")
        return 1

    print(f"Listening on {args.port} at {args.baud} baud.")
    print("Expected CSV: timestamp_ms,IMU1_X,IMU1_Y,IMU1_Z,IMU2_X,IMU2_Y,IMU2_Z,status")
    print("Close the plot window to stop.")

    plt.style.use("default")
    fig, axes = plt.subplots(3, 1, figsize=(12, 8), sharex=True)
    fig.canvas.manager.set_window_title("Live IMU Joint Degree Monitor")
    fig.suptitle("Live calibrated IMU angles", fontsize=15, fontweight="bold")

    axis_configs = [
        ("X axis angle", "imu1_x", "imu2_x"),
        ("Y axis angle", "imu1_y", "imu2_y"),
        ("Z axis angle", "imu1_z", "imu2_z"),
    ]

    lines = []
    for ax, (title, key1, key2) in zip(axes, axis_configs):
        line1, = ax.plot([], [], label=f"IMU 1 {title.split()[0]}", linewidth=1.8)
        line2, = ax.plot([], [], label=f"IMU 2 {title.split()[0]}", linewidth=1.8)
        ax.set_ylabel("Angle (deg)")
        ax.set_title(title, loc="left", fontsize=10)
        ax.grid(True, alpha=0.3)
        ax.legend(loc="upper left", ncol=2)
        if args.ymin is not None and args.ymax is not None:
            ax.set_ylim(args.ymin, args.ymax)
        lines.append((line1, line2))

    axes[-1].set_xlabel("Elapsed time (s)")
    status_text = fig.text(0.01, 0.01, "Waiting for serial data...", fontsize=9)
    fig.tight_layout(rect=(0, 0.04, 1, 0.95))

    start_timestamp = None

    def update(_frame):
        nonlocal start_timestamp
        rows, last_status = reader.snapshot()

        if rows:
            if start_timestamp is None:
                start_timestamp = rows[0]["time_s"]

            x = [r["time_s"] - start_timestamp for r in rows]
            for (line1, line2), (_, key1, key2) in zip(lines, axis_configs):
                line1.set_data(x, [r[key1] for r in rows])
                line2.set_data(x, [r[key2] for r in rows])

            right = x[-1]
            left = max(0.0, right - args.window)
            for ax in axes:
                ax.set_xlim(left, max(args.window, right))
                if args.ymin is None or args.ymax is None:
                    ax.relim()
                    ax.autoscale_view(scalex=False, scaley=True)

            latest = rows[-1]
            status_text.set_text(
                f"IMU1  X: {latest['imu1_x']:7.2f}°  "
                f"Y: {latest['imu1_y']:7.2f}°  Z: {latest['imu1_z']:7.2f}°     "
                f"IMU2  X: {latest['imu2_x']:7.2f}°  "
                f"Y: {latest['imu2_y']:7.2f}°  Z: {latest['imu2_z']:7.2f}°     "
                f"Status: {last_status}     "
                f"Valid: {reader.valid_count}  Invalid: {reader.invalid_count}"
            )
        elif reader.last_error:
            status_text.set_text(f"Serial error: {reader.last_error}")
        else:
            status_text.set_text(
                f"Waiting for data... Valid: {reader.valid_count}  "
                f"Invalid: {reader.invalid_count}"
            )

        return [line for pair in lines for line in pair] + [status_text]

    animation = FuncAnimation(fig, update, interval=100, blit=False, cache_frame_data=False)

    try:
        plt.show()
    except KeyboardInterrupt:
        pass
    finally:
        reader.close()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
