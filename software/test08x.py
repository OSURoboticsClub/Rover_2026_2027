#!/usr/bin/env python3
"""Test a BNO085 in UART-SHTP mode via the Adafruit CircuitPython BNO08x library.

Setup:
    pip install pyserial adafruit-circuitpython-bno08x
Wiring (3.3V logic): IMU TX -> adapter RX, IMU RX -> adapter TX, GND, 3.3V.
IMU strapped for UART-SHTP (PS1=1, PS0=0). Runs at 3,000,000 baud, so the
USB-UART adapter must support that (FT232R/H, CP2102N, CH343, ...).

Usage: python3 test_bno085_adafruit.py [port] [seconds]
"""
import math
import sys
import time

import serial
from adafruit_bno08x import (
    BNO_REPORT_ACCELEROMETER,
    BNO_REPORT_GYROSCOPE,
    BNO_REPORT_ROTATION_VECTOR,
)
from adafruit_bno08x.uart import BNO08X_UART

PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB0"
DURATION = float(sys.argv[2]) if len(sys.argv) > 2 else 10.0
BAUD = 3_000_000


def quat_to_euler(i, j, k, r):
    roll = math.atan2(2 * (r * i + j * k), 1 - 2 * (i * i + j * j))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (r * j - k * i))))
    yaw = math.atan2(2 * (r * k + i * j), 1 - 2 * (j * j + k * k))
    return tuple(math.degrees(a) for a in (roll, pitch, yaw))


def main():
    try:
        uart = serial.Serial(PORT, BAUD, timeout=0.1)
    except (serial.SerialException, ValueError, OSError) as e:
        sys.exit(f"Could not open {PORT} at {BAUD} baud: {e}")

    print(f"Connecting to BNO085 on {PORT} @ {BAUD} baud...")
    try:
        # The library's UART class only needs read/write/in_waiting, which pyserial provides.
        bno = BNO08X_UART(uart)
    except Exception as e:  # library raises RuntimeError("Could not read ID") etc.
        sys.exit(f"FAIL: could not initialize the BNO085 ({type(e).__name__}: {e}).\n"
                 "Check TX/RX wiring (both directions), power, PS0/PS1 straps, and that the "
                 "adapter really supports 3 Mbaud. Power-cycle the IMU and retry.")

    ids = getattr(bno, "product_ids", None)
    if ids:
        print("Product IDs:", ids)

    bno.enable_feature(BNO_REPORT_ROTATION_VECTOR)
    bno.enable_feature(BNO_REPORT_ACCELEROMETER)
    bno.enable_feature(BNO_REPORT_GYROSCOPE)

    n = 0
    last = None
    start = time.time()
    while time.time() - start < DURATION:
        try:
            quat = bno.quaternion
            accel = bno.acceleration
            gyro = bno.gyro
        except Exception as e:
            print(f"read error: {type(e).__name__}: {e}")
            time.sleep(0.1)
            continue
        roll, pitch, yaw = quat_to_euler(*quat)
        last = accel
        n += 1
        print(f"roll={roll:7.2f} pitch={pitch:7.2f} yaw={yaw:7.2f} deg | "
              f"acc=({accel[0]:6.2f}, {accel[1]:6.2f}, {accel[2]:6.2f}) m/s^2 | "
              f"gyro=({gyro[0]:6.3f}, {gyro[1]:6.3f}, {gyro[2]:6.3f}) rad/s")
        time.sleep(0.2)

    if n and last:
        mag = math.sqrt(sum(a * a for a in last))
        print(f"\nPASS: {n} samples. |accel| = {mag:.2f} m/s^2 (~9.8 when stationary).")
    else:
        print("\nFAIL: initialized but no valid samples were read.")


if __name__ == "__main__":
    main()
