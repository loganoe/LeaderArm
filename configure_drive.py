#!/usr/bin/env python3
# /// script
# requires-python = ">=3.10"
# dependencies = [
#   "hidapi>=0.14.0",
# ]
# ///
"""Read or configure the leader arm's persistent direct-drive settings.

Examples:
    uv run configure_drive.py --show
    uv run configure_drive.py --deadzone 0.15 --linear-speed 0.2 --angular-speed 1.0
    uv run configure_drive.py --deadman --invert-y
    uv run configure_drive.py --center-current
    uv run configure_drive.py --disable
"""

from __future__ import annotations

import argparse
import struct
import time
from dataclasses import dataclass, replace


PRODUCT_NAME = "Leader Arm Sensors"
DRIVE_CONFIG_REPORT_ID = 9
DRIVE_CONFIG_MAGIC = 0x4344
DRIVE_CONFIG_VERSION = 1
CONFIG_STRUCT = struct.Struct("<HBBHHHHHH")
FLAG_ENABLED = 1 << 0
FLAG_DEADMAN = 1 << 1
FLAG_INVERT_X = 1 << 2
FLAG_INVERT_Y = 1 << 3


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for value in data:
        crc ^= value << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


@dataclass(frozen=True)
class DriveConfig:
    flags: int
    deadzone_permille: int
    linear_mm_s: int
    angular_mrad_s: int
    center_x: int
    center_y: int

    def payload(self) -> bytes:
        prefix = CONFIG_STRUCT.pack(
            DRIVE_CONFIG_MAGIC,
            DRIVE_CONFIG_VERSION,
            self.flags,
            self.deadzone_permille,
            self.linear_mm_s,
            self.angular_mrad_s,
            self.center_x,
            self.center_y,
            0,
        )
        return prefix[:-2] + struct.pack("<H", crc16_ccitt(prefix[:-2]))


def decode_config(packet: bytes) -> DriveConfig:
    magic_bytes = struct.pack("<H", DRIVE_CONFIG_MAGIC)
    if len(packet) >= CONFIG_STRUCT.size + 1 and packet[0] == DRIVE_CONFIG_REPORT_ID:
        packet = packet[1 : CONFIG_STRUCT.size + 1]
    elif len(packet) >= CONFIG_STRUCT.size and packet[:2] == magic_bytes:
        packet = packet[: CONFIG_STRUCT.size]
    else:
        raise RuntimeError("firmware did not return a direct-drive config report")
    values = CONFIG_STRUCT.unpack(packet)
    magic, version, flags, deadzone, linear, angular, center_x, center_y, received_crc = values
    if magic != DRIVE_CONFIG_MAGIC or version != DRIVE_CONFIG_VERSION:
        raise RuntimeError("unsupported direct-drive config report")
    if crc16_ccitt(packet[:-2]) != received_crc:
        raise RuntimeError("direct-drive config CRC mismatch")
    return DriveConfig(flags, deadzone, linear, angular, center_x, center_y)


def open_device(path: str | None):
    try:
        import hid
    except ImportError as exc:
        raise RuntimeError("missing hidapi; run this script with: uv run configure_drive.py") from exc
    candidates = [item for item in hid.enumerate() if item.get("product_string") == PRODUCT_NAME]
    if path:
        requested = path.encode() if isinstance(path, str) else path
        candidates = [item for item in candidates if item.get("path") == requested]
    if not candidates:
        raise RuntimeError(f"no '{PRODUCT_NAME}' HID device found")
    device = hid.device()
    device.open_path(candidates[0]["path"])
    return device


def read_config(device) -> DriveConfig:
    packet = bytes(device.get_feature_report(DRIVE_CONFIG_REPORT_ID, CONFIG_STRUCT.size + 1))
    return decode_config(packet)


def set_flag(flags: int, bit: int, value: bool | None) -> int:
    if value is None:
        return flags
    return flags | bit if value else flags & ~bit


def print_config(config: DriveConfig) -> None:
    print(f"enabled:       {bool(config.flags & FLAG_ENABLED)}")
    print(f"deadman:       {bool(config.flags & FLAG_DEADMAN)}")
    print(f"invert x:      {bool(config.flags & FLAG_INVERT_X)}")
    print(f"invert y:      {bool(config.flags & FLAG_INVERT_Y)}")
    print(f"deadzone:      {config.deadzone_permille / 1000:.3f}")
    print(f"linear speed:  {config.linear_mm_s / 1000:.3f} m/s")
    print(f"angular speed: {config.angular_mrad_s / 1000:.3f} rad/s")
    print(f"center x/y:    {config.center_x} / {config.center_y}")


def optional_bool(parser: argparse.ArgumentParser, name: str, help_text: str) -> None:
    parser.add_argument(
        f"--{name}",
        dest=name.replace("-", "_"),
        action=argparse.BooleanOptionalAction,
        default=None,
        help=help_text,
    )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--path", help="exact HID path when multiple leader arms are connected")
    parser.add_argument("--show", action="store_true", help="show the saved configuration")
    enabled = parser.add_mutually_exclusive_group()
    enabled.add_argument("--enable", dest="enable", action="store_true", help="enable direct ESP-NOW drive teleop")
    enabled.add_argument("--disable", dest="enable", action="store_false", help="disable direct ESP-NOW drive teleop")
    parser.set_defaults(enable=None)
    optional_bool(parser, "deadman", "require holding the joystick switch to move")
    optional_bool(parser, "invert-x", "reverse forward/reverse joystick direction")
    optional_bool(parser, "invert-y", "reverse turn joystick direction")
    parser.add_argument("--deadzone", type=float, help="axis deadzone from 0.0 up to 0.999")
    parser.add_argument("--linear-speed", type=float, help="maximum linear speed in m/s")
    parser.add_argument("--angular-speed", type=float, help="maximum angular speed in rad/s")
    parser.add_argument("--center-x", type=int, help="raw 12-bit joystick X center")
    parser.add_argument("--center-y", type=int, help="raw 12-bit joystick Y center")
    parser.add_argument(
        "--center-current",
        action="store_true",
        help="save the current joystick position as X/Y center (keep the stick released)",
    )
    return parser


def main() -> int:
    args = build_parser().parse_args()
    device = None
    try:
        device = open_device(args.path)
        current = read_config(device)
        flags = current.flags
        flags = set_flag(flags, FLAG_ENABLED, args.enable)
        flags = set_flag(flags, FLAG_DEADMAN, args.deadman)
        flags = set_flag(flags, FLAG_INVERT_X, args.invert_x)
        flags = set_flag(flags, FLAG_INVERT_Y, args.invert_y)
        updated = replace(current, flags=flags)
        if args.deadzone is not None:
            if not 0 <= args.deadzone < 1:
                raise ValueError("--deadzone must be at least 0 and less than 1")
            updated = replace(updated, deadzone_permille=round(args.deadzone * 1000))
        if args.linear_speed is not None:
            if not 0 < args.linear_speed <= 2:
                raise ValueError("--linear-speed must be greater than 0 and at most 2 m/s")
            updated = replace(updated, linear_mm_s=round(args.linear_speed * 1000))
        if args.angular_speed is not None:
            if not 0 < args.angular_speed <= 10:
                raise ValueError("--angular-speed must be greater than 0 and at most 10 rad/s")
            updated = replace(updated, angular_mrad_s=round(args.angular_speed * 1000))
        if args.center_x is not None:
            updated = replace(updated, center_x=args.center_x)
        if args.center_y is not None:
            updated = replace(updated, center_y=args.center_y)
        if args.center_current:
            joystick = bytes(device.get_feature_report(8, 11))
            if len(joystick) >= 11 and joystick[0] == 8:
                joystick = joystick[1:11]
            if len(joystick) < 10:
                raise RuntimeError("firmware did not return a joystick report")
            _, _, center_x, center_y, _, _ = struct.unpack("<HBHHBH", joystick[:10])
            updated = replace(updated, center_x=center_x, center_y=center_y)
        if not 0 < updated.center_x < 4095 or not 0 < updated.center_y < 4095:
            raise ValueError("joystick centers must be between 1 and 4094")

        changed = updated != current
        if changed:
            sent = device.send_feature_report(bytes([DRIVE_CONFIG_REPORT_ID]) + updated.payload())
            if sent <= 0:
                raise RuntimeError("failed to send direct-drive configuration")
            time.sleep(0.1)
            verified = read_config(device)
            if verified != updated:
                raise RuntimeError("firmware did not retain the requested configuration")
            print("Direct-drive configuration saved on the leader arm.")
        elif not args.show:
            print("No settings changed.")
        print_config(updated if changed else current)
        return 0
    except (OSError, RuntimeError, ValueError) as exc:
        print(f"error: {exc}")
        return 2
    finally:
        if device is not None:
            device.close()


if __name__ == "__main__":
    raise SystemExit(main())
