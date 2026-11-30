#!/usr/bin/env python3
"""Antdroid PCA9685 Bench Bring-Up, Calibration, and Soak Test Tool (Milestone E3 / Subphase 2.3).

Supports both real Raspberry Pi 5 I2C hardware (via smbus2 on /dev/i2c-1) and
robot-free verification via --dry-run (in-memory I2C bus emulator).

Modes:
  --all-off                         Inhibit all PWM channels on 0x40 and 0x41 immediately.
  --neutral                         Command default standing posture on all 18 servos.
  --calibration-zero                Command mechanical zero (q_urdf = 0) on all 18 servos.
  --trim <joint_name> <delta_rad>   Adjust trim_rad in servo_calibration.yaml and save.
  --soak-test                       Run synchronized sinusoidal 18-servo batched writes,
                                    reporting cycle latency percentiles and bus utilization.
"""

from __future__ import annotations

import argparse
import math
import pathlib
import re
import sys
import time
from dataclasses import dataclass
from typing import Dict, List, Protocol


# PCA9685 registers
REG_MODE1 = 0x00
REG_MODE2 = 0x01
REG_LED0_ON_L = 0x06
REG_ALL_LED_OFF_H = 0xFD
REG_PRE_SCALE = 0xFE

MODE1_ALLCALL = 0x01
MODE1_SLEEP = 0x10
MODE1_AI = 0x20
MODE2_OUTDRV = 0x04
FULL_OFF_BIT = 0x10

JOINTS_ORDER: List[str] = [
    "lf_coxa_joint", "lf_femur_joint", "lf_tibia_joint",
    "rf_coxa_joint", "rf_femur_joint", "rf_tibia_joint",
    "lm_coxa_joint", "lm_femur_joint", "lm_tibia_joint",
    "rm_coxa_joint", "rm_femur_joint", "rm_tibia_joint",
    "lr_coxa_joint", "lr_femur_joint", "lr_tibia_joint",
    "rr_coxa_joint", "rr_femur_joint", "rr_tibia_joint",
]

# Standard standing stance URDF angles [rad] (FootDistance=120mm, FootHeight=-110mm)
STANDARD_STANCE_RAD: Dict[str, float] = {
    jname: (
        0.0 if "coxa" in jname
        else (-0.68958555 if "femur" in jname else 0.61212541)
    )
    for jname in JOINTS_ORDER
}


@dataclass
class JointCal:
    board: int
    channel: int
    neutral_deg: float
    direction: int
    min_us: float
    max_us: float
    trim_rad: float


class I2cBusAdapter(Protocol):
    def write_byte_data(self, addr: int, register: int, value: int) -> None: ...
    def write_i2c_block_data(self, addr: int, register: int, data: List[int]) -> None: ...
    def close(self) -> None: ...


class MockSmBus:
    """In-memory SMBus stand-in for --dry-run testing without physical I2C hardware."""

    def __init__(self) -> None:
        self.registers: Dict[int, bytearray] = {
            0x40: bytearray(256),
            0x41: bytearray(256),
        }
        self.block_writes: int = 0

    def write_byte_data(self, addr: int, register: int, value: int) -> None:
        if addr not in self.registers:
            self.registers[addr] = bytearray(256)
        self.registers[addr][register & 0xFF] = value & 0xFF

    def write_i2c_block_data(self, addr: int, register: int, data: List[int]) -> None:
        if addr not in self.registers:
            self.registers[addr] = bytearray(256)
        for idx, val in enumerate(data):
            self.registers[addr][(register + idx) & 0xFF] = val & 0xFF
        self.block_writes += 1

    def close(self) -> None:
        pass


class LinuxDevI2cBus:
    """Native Linux I2C adapter using smbus2 (or /dev/i2c-* ioctl fallback)."""

    def __init__(self, device_path: str) -> None:
        m = re.search(r"i2c-(\d+)$", device_path)
        bus_num = int(m.group(1)) if m else 1
        import smbus2  # type: ignore[import-untyped]
        self._bus = smbus2.SMBus(bus_num)
        self._i2c_msg = smbus2.i2c_msg

    def write_byte_data(self, addr: int, register: int, value: int) -> None:
        self._bus.write_byte_data(addr, register, value)

    def write_i2c_block_data(self, addr: int, register: int, data: List[int]) -> None:
        # Use a single raw I2C write message to support 36-byte payloads (> 32-byte SMBus limit)
        msg = self._i2c_msg.write(addr, [register, *data])
        self._bus.i2c_rdwr(msg)

    def close(self) -> None:
        self._bus.close()


def load_calibration_yaml(yaml_path: pathlib.Path) -> tuple[Dict[str, str], Dict[str, JointCal]]:
    text = yaml_path.read_text(encoding="utf-8")
    raw_kv: Dict[str, str] = {}
    for line in text.splitlines():
        clean = line.split("#", 1)[0].strip()
        if not clean or ":" not in clean:
            continue
        k, v = clean.split(":", 1)
        raw_kv[k.strip()] = v.strip().strip('"').strip("'")

    joints: Dict[str, JointCal] = {}
    for jname in JOINTS_ORDER:
        joints[jname] = JointCal(
            board=int(raw_kv[f"{jname}_board"], 0),
            channel=int(raw_kv[f"{jname}_channel"], 0),
            neutral_deg=float(raw_kv[f"{jname}_neutral_deg"]),
            direction=int(raw_kv[f"{jname}_direction"]),
            min_us=float(raw_kv[f"{jname}_min_us"]),
            max_us=float(raw_kv[f"{jname}_max_us"]),
            trim_rad=float(raw_kv[f"{jname}_trim_rad"]),
        )
    return raw_kv, joints


def update_trim_in_yaml(yaml_path: pathlib.Path, joint_name: str, delta_rad: float) -> float:
    if joint_name not in JOINTS_ORDER:
        raise ValueError(f"Unknown joint name '{joint_name}'. Must be one of {JOINTS_ORDER}")

    _, joints = load_calibration_yaml(yaml_path)
    new_trim = round(joints[joint_name].trim_rad + delta_rad, 6)
    target_key = f"{joint_name}_trim_rad"

    lines = yaml_path.read_text(encoding="utf-8").splitlines()
    updated_lines: List[str] = []
    replaced = False
    for line in lines:
        stripped = line.lstrip()
        if stripped.startswith(f"{target_key}:"):
            updated_lines.append(f"{target_key}: {new_trim:.6f}")
            replaced = True
        else:
            updated_lines.append(line)

    if not replaced:
        raise RuntimeError(f"Key '{target_key}' not found in {yaml_path}")

    yaml_path.write_text("\n".join(updated_lines) + "\n", encoding="utf-8")
    return new_trim


def angle_rad_to_ticks(
    cal: JointCal,
    urdf_angle_rad: float,
    pwm_frequency_hz: float,
) -> int:
    adjusted_rad = urdf_angle_rad + cal.trim_rad
    delta_deg = cal.direction * math.degrees(adjusted_rad)
    servo_deg = max(1.0, min(179.0, cal.neutral_deg + delta_deg))
    pulse_us = cal.min_us + (servo_deg / 180.0) * (cal.max_us - cal.min_us)
    pulse_us = max(cal.min_us, min(cal.max_us, pulse_us))
    frame_period_us = 1_000_000.0 / pwm_frequency_hz
    ticks = int(round((pulse_us / frame_period_us) * 4096.0))
    return max(0, min(4095, ticks))


def init_pca9685_boards(
    bus: I2cBusAdapter,
    boards: List[int],
    pwm_frequency_hz: float,
    oscillator_hz: float,
) -> None:
    prescale = max(3, min(255, int(round(oscillator_hz / (4096.0 * pwm_frequency_hz)) - 1)))
    for addr in boards:
        bus.write_byte_data(addr, REG_ALL_LED_OFF_H, FULL_OFF_BIT)
        bus.write_byte_data(addr, REG_MODE1, MODE1_SLEEP | MODE1_AI)
        bus.write_byte_data(addr, REG_PRE_SCALE, prescale)
        bus.write_byte_data(addr, REG_MODE2, MODE2_OUTDRV)
        bus.write_byte_data(addr, REG_MODE1, MODE1_AI | MODE1_ALLCALL)
    time.sleep(0.001)


def write_all_joints_batch(
    bus: I2cBusAdapter,
    left_addr: int,
    right_addr: int,
    joints: Dict[str, JointCal],
    angles_rad: Dict[str, float],
    pwm_frequency_hz: float,
) -> None:
    left_payload = [0] * (9 * 4)
    right_payload = [0] * (9 * 4)

    for jname in JOINTS_ORDER:
        cal = joints[jname]
        ticks = angle_rad_to_ticks(cal, angles_rad[jname], pwm_frequency_hz)
        offset = cal.channel * 4
        target = left_payload if cal.board == left_addr else right_payload
        target[offset + 0] = 0x00
        target[offset + 1] = 0x00
        target[offset + 2] = ticks & 0xFF
        target[offset + 3] = (ticks >> 8) & 0x0F

    bus.write_i2c_block_data(left_addr, REG_LED0_ON_L, left_payload)
    bus.write_i2c_block_data(right_addr, REG_LED0_ON_L, right_payload)


def percentile(samples: List[float], q: float) -> float:
    if not samples:
        return 0.0
    ordered = sorted(samples)
    pos = (len(ordered) - 1) * (q / 100.0)
    lo = int(math.floor(pos))
    hi = int(math.ceil(pos))
    if lo == hi:
        return ordered[lo]
    return ordered[lo] + (ordered[hi] - ordered[lo]) * (pos - lo)


def main(argv: List[str] | None = None) -> int:
    default_yaml = (
        pathlib.Path(__file__).resolve().parent.parent / "config" / "servo_calibration.yaml"
    )
    parser = argparse.ArgumentParser(description="Antdroid PCA9685 Bench & Calibration Tool")
    parser.add_argument("--config", type=pathlib.Path, default=default_yaml)
    parser.add_argument("--dry-run", action="store_true", help="Use in-memory mock I2C bus")
    parser.add_argument("--all-off", action="store_true", help="Disable all servo PWM outputs")
    parser.add_argument("--neutral", action="store_true", help="Move to standard standing stance")
    parser.add_argument(
        "--calibration-zero", action="store_true", help="Move to URDF zero angles"
    )
    parser.add_argument(
        "--trim",
        nargs=2,
        metavar=("JOINT_NAME", "DELTA_RAD"),
        help="Add DELTA_RAD to JOINT_NAME trim in servo_calibration.yaml",
    )
    parser.add_argument("--soak-test", action="store_true", help="Run batched write soak test")
    parser.add_argument("--rate-hz", type=float, default=50.0)
    parser.add_argument("--duration-s", type=float, default=2.0)

    args = parser.parse_args(argv)

    if args.trim:
        jname, delta_str = args.trim
        new_trim = update_trim_in_yaml(args.config, jname, float(delta_str))
        print(f"[TRIM] Updated {jname}_trim_rad = {new_trim:.6f} rad in {args.config}")

    meta, joints = load_calibration_yaml(args.config)
    i2c_device = meta.get("i2c_device", "/dev/i2c-1")
    pwm_freq = float(meta.get("pwm_frequency_hz", "50.0"))
    osc_hz = float(meta.get("oscillator_clock_hz", "25000000.0"))
    left_addr = int(meta.get("left_board_address", "64"), 0)
    right_addr = int(meta.get("right_board_address", "65"), 0)

    bus: I2cBusAdapter = MockSmBus() if args.dry_run else LinuxDevI2cBus(i2c_device)
    try:
        init_pca9685_boards(bus, [left_addr, right_addr], pwm_freq, osc_hz)

        if args.all_off:
            bus.write_byte_data(left_addr, REG_ALL_LED_OFF_H, FULL_OFF_BIT)
            bus.write_byte_data(right_addr, REG_ALL_LED_OFF_H, FULL_OFF_BIT)
            print(f"[ALL-OFF] Inhibited all outputs on 0x{left_addr:02X} and 0x{right_addr:02X}")
            return 0

        if args.calibration_zero:
            zero_angles = {j: 0.0 for j in JOINTS_ORDER}
            write_all_joints_batch(bus, left_addr, right_addr, joints, zero_angles, pwm_freq)
            print("[CALIBRATION-ZERO] Commanded URDF q=0 rad on all 18 channels")
            return 0

        if args.neutral:
            write_all_joints_batch(
                bus, left_addr, right_addr, joints, STANDARD_STANCE_RAD, pwm_freq
            )
            print("[NEUTRAL] Commanded standard standing stance on all 18 channels")
            return 0

        if args.soak_test:
            period_s = 1.0 / args.rate_hz
            total_cycles = max(1, int(round(args.duration_s * args.rate_hz)))
            latencies_ms: List[float] = []
            errors = 0

            for cycle in range(total_cycles):
                t_s = cycle * period_s
                sweep_offset = math.radians(5.0) * math.sin(2.0 * math.pi * 0.5 * t_s)
                cmd_angles = {
                    j: STANDARD_STANCE_RAD[j] + sweep_offset for j in JOINTS_ORDER
                }
                t0 = time.perf_counter()
                try:
                    write_all_joints_batch(
                        bus, left_addr, right_addr, joints, cmd_angles, pwm_freq
                    )
                except OSError:
                    errors += 1
                latencies_ms.append((time.perf_counter() - t0) * 1000.0)

                if not args.dry_run:
                    elapsed = time.perf_counter() - t0
                    if elapsed < period_s:
                        time.sleep(period_s - elapsed)

            # Theoretical 400 kHz I2C wire time for 2 x (1 addr + 1 reg + 36 data bytes) * 9 bits
            wire_bits_per_cycle = 2 * 38 * 9
            wire_time_ms = (wire_bits_per_cycle / 400_000.0) * 1000.0
            bus_util_pct = (wire_time_ms / (period_s * 1000.0)) * 100.0

            print(
                f"[SOAK-TEST] cycles={total_cycles} rate={args.rate_hz:.1f}Hz "
                f"errors={errors} wire_est={wire_time_ms:.2f}ms ({bus_util_pct:.1f}% @ 400kHz) "
                f"write_latency_ms: p50={percentile(latencies_ms, 50):.3f} "
                f"p95={percentile(latencies_ms, 95):.3f} "
                f"p99={percentile(latencies_ms, 99):.3f}"
            )
            return 0 if errors == 0 else 1

    finally:
        bus.close()

    return 0


if __name__ == "__main__":
    sys.exit(main())
