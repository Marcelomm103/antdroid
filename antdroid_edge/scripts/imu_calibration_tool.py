#!/usr/bin/env python3
"""Antdroid MPU6050 IMU Bench Check & Stationary Bias Calibration Tool (Subphase 2.5).

Reads raw accelerometer and gyroscope samples from /dev/i2c-3 (0x68) or --dry-run,
computes stationary gyroscope biases and mounting RPY offsets, and prints YAML snippet
for hexapod_geometry.yaml / edge_controllers.yaml.
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from typing import List


def main(argv: List[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Antdroid MPU6050 Calibration Tool")
    parser.add_argument("--i2c-bus", type=int, default=3, help="I2C bus number (default: 3)")
    parser.add_argument("--address", type=lambda x: int(x, 0), default=0x68)
    parser.add_argument("--samples", type=int, default=200)
    parser.add_argument("--dry-run", action="store_true", help="Run against synthetic level IMU")
    args = parser.parse_args(argv)

    if args.dry_run:
        ax_m_s2, ay_m_s2, az_m_s2 = 0.0, 0.0, 9.80665
        gx_bias, gy_bias, gz_bias = 0.0005, -0.0003, 0.0001
    else:
        import smbus2  # type: ignore[import-untyped]
        bus = smbus2.SMBus(args.i2c_bus)
        try:
            bus.write_byte_data(args.address, 0x6B, 0x01)
            bus.write_byte_data(args.address, 0x1A, 0x03)
            bus.write_byte_data(args.address, 0x1B, 0x08)
            bus.write_byte_data(args.address, 0x1C, 0x08)
            time.sleep(0.05)

            sum_ax = sum_ay = sum_az = 0.0
            sum_gx = sum_gy = sum_gz = 0.0
            for _ in range(args.samples):
                raw = bus.read_i2c_block_data(args.address, 0x3B, 14)

                def s16(msb: int, lsb: int) -> int:
                    v = (msb << 8) | lsb
                    return v - 65536 if v >= 32768 else v

                sum_ax += s16(raw[0], raw[1]) * (9.80665 / 8192.0)
                sum_ay += s16(raw[2], raw[3]) * (9.80665 / 8192.0)
                sum_az += s16(raw[4], raw[5]) * (9.80665 / 8192.0)
                sum_gx += math.radians(s16(raw[8], raw[9]) / 65.5)
                sum_gy += math.radians(s16(raw[10], raw[11]) / 65.5)
                sum_gz += math.radians(s16(raw[12], raw[13]) / 65.5)
                time.sleep(0.002)

            inv_n = 1.0 / max(1, args.samples)
            ax_m_s2, ay_m_s2, az_m_s2 = sum_ax * inv_n, sum_ay * inv_n, sum_az * inv_n
            gx_bias, gy_bias, gz_bias = sum_gx * inv_n, sum_gy * inv_n, sum_gz * inv_n
        finally:
            bus.close()

    roll_rad = math.atan2(ay_m_s2, az_m_s2)
    pitch_rad = math.atan2(-ax_m_s2, math.hypot(ay_m_s2, az_m_s2))

    print(
        f"[IMU-CALIBRATION] samples={args.samples} "
        f"gravity=({ax_m_s2:.3f}, {ay_m_s2:.3f}, {az_m_s2:.3f}) m/s^2 "
        f"gyro_bias=({gx_bias:.6f}, {gy_bias:.6f}, {gz_bias:.6f}) rad/s "
        f"static_rpy=({math.degrees(roll_rad):.2f} deg, {math.degrees(pitch_rad):.2f} deg)"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
