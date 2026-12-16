#!/usr/bin/env python3
"""Read-only information monitor for CTAG2F120 and CTAG2F90-D grippers."""

import argparse
from datetime import datetime
import sys
import time

import minimalmodbus
import serial

from .GripperInstance import GripperInstance
from .GripperInstance import MODEL_CTAG2F120
from .GripperInstance import MODEL_CTAG2F90D
from .GripperInstance import SUPPORTED_MODELS
from .GripperInstance import combine_signed_int32


class ReadOnlyGripperInfo:
    """Read model-specific feedback without exposing register writes."""

    def __init__(
        self,
        port=None,
        slave_id=None,
        model=MODEL_CTAG2F120,
        baudrate=115200,
        timeout=1.0,
        instrument=None,
    ):
        if model not in SUPPORTED_MODELS:
            raise ValueError(f"unsupported gripper model: {model}")
        self.model = model

        if instrument is not None:
            self.instrument = instrument
            return

        if port is None or slave_id is None:
            raise ValueError("port and slave_id are required for a hardware connection")
        self.instrument = minimalmodbus.Instrument(port, slave_id)
        self.instrument.serial.baudrate = baudrate
        self.instrument.serial.bytesize = 8
        self.instrument.serial.parity = serial.PARITY_NONE
        self.instrument.serial.stopbits = 1
        self.instrument.serial.timeout = timeout
        self.instrument.mode = minimalmodbus.MODE_RTU
        self.instrument.clear_buffers_before_each_transaction = True

    def _read_register(self, address):
        return self.instrument.read_register(address, functioncode=3)

    def read(self):
        if self.model == MODEL_CTAG2F120:
            position_high = self._read_register(
                GripperInstance.REG_120_USER_POS_HIGH
            )
            position_low = self._read_register(
                GripperInstance.REG_120_USER_POS_LOW
            )
            position = combine_signed_int32(position_high, position_low)
            return {
                "model": self.model,
                "position": position,
                "position_mm": position / 100.0,
                "speed": self._read_register(GripperInstance.REG_120_REAL_SPEED),
                "current": self._read_register(GripperInstance.REG_120_REAL_CURRENT),
                "alarm": self._read_register(GripperInstance.REG_120_ALARM),
            }

        position_high = self._read_register(
            GripperInstance.REG_90D_REAL_POS_HIGH
        )
        position_low = self._read_register(
            GripperInstance.REG_90D_REAL_POS_LOW
        )
        return {
            "model": self.model,
            "position": combine_signed_int32(position_high, position_low),
            "speed": self._read_register(GripperInstance.REG_90D_REAL_SPEED),
            "current": self._read_register(GripperInstance.REG_90D_REAL_CURRENT),
        }


def format_snapshot(snapshot):
    if snapshot["model"] == MODEL_CTAG2F120:
        return (
            f"model=CTAG2F120  "
            f"position={snapshot['position']} ({snapshot['position_mm']:.2f} mm)  "
            f"speed={snapshot['speed']}  "
            f"current={snapshot['current']}  "
            f"alarm=0x{snapshot['alarm']:04X}"
        )
    return (
        f"model=CTAG2F90-D  "
        f"position={snapshot['position']}  "
        f"speed={snapshot['speed']}  "
        f"current={snapshot['current']}"
    )


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description="Read gripper information without sending motion commands."
    )
    parser.add_argument("--port", required=True, help="confirmed gripper-bus serial port")
    parser.add_argument(
        "--slave-id",
        type=int,
        required=True,
        help="confirmed Modbus address of the gripper",
    )
    parser.add_argument(
        "--model",
        choices=SUPPORTED_MODELS,
        default=MODEL_CTAG2F120,
        help="gripper model (default: ctag2f120)",
    )
    parser.add_argument("--baudrate", type=int, default=115200)
    parser.add_argument("--timeout", type=float, default=1.0, help="serial timeout in seconds")
    parser.add_argument("--interval", type=float, default=0.5, help="poll interval in seconds")
    parser.add_argument("--once", action="store_true", help="read once and exit")
    args = parser.parse_args(argv)

    if not 1 <= args.slave_id <= 247:
        parser.error("--slave-id must be in [1, 247]")
    if args.baudrate <= 0:
        parser.error("--baudrate must be greater than zero")
    if args.timeout <= 0:
        parser.error("--timeout must be greater than zero")
    if args.interval < 0:
        parser.error("--interval must be zero or greater")
    return args


def main(argv=None):
    args = parse_args(argv)
    reader = ReadOnlyGripperInfo(
        port=args.port,
        slave_id=args.slave_id,
        model=args.model,
        baudrate=args.baudrate,
        timeout=args.timeout,
    )

    try:
        while True:
            try:
                snapshot = reader.read()
                timestamp = datetime.now().isoformat(timespec="milliseconds")
                print(f"[{timestamp}] {format_snapshot(snapshot)}", flush=True)
            except Exception as error:
                print(f"读取夹爪信息失败: {error}", file=sys.stderr, flush=True)
                if args.once:
                    return 1

            if args.once:
                return 0
            time.sleep(args.interval)
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
