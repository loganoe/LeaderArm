#!/usr/bin/env python3
# /// script
# requires-python = ">=3.10"
# dependencies = [
#   "hidapi>=0.14.0",
#   "matplotlib>=3.9",
# ]
# ///
"""Log and visualize Leader Arm USB HID sensor reports.

Five physical AS5600 sensors are read over I2C through a TCA9548A
multiplexer: base, shoulder, elbow, and the two differential-wrist sensors.
The two differential readings are converted to wrist pitch/roll in software.

Run with hardware:
    uv run preview.py

Hold the arm straight up and click "Set Straight-Up Zero" to save a reference
that is loaded automatically on future runs.

Run without hardware to exercise the viewer:
    uv run preview.py --demo

On Linux, HID access may require running once with sudo or installing a udev
rule for the device. `uv run preview.py --list` prints candidate HID devices.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import struct
import sys
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Optional, Sequence


PRODUCT_NAME = "Leader Arm Sensors"
REPORT_MAGIC = 0x4C41
PROTOCOL_VERSION = 4
REPORT_STRUCT_V4 = struct.Struct("<HBBII5HiBHH3B")
REPORT_SIZE = REPORT_STRUCT_V4.size
SENSOR_NAMES = (
    "base",
    "shoulder",
    "elbow",
    "diff_1",
    "diff_2",
)
SENSOR_SOURCES = (
    "I2C/TCA0",
    "I2C/TCA1",
    "I2C/TCA2",
    "I2C/TCA3",
    "I2C/TCA4",
)
JOINT_NAMES = (
    "base",
    "shoulder",
    "elbow",
    "forearm_roll",
    "wrist_pitch",
    "wrist_roll",
)
RAW_COUNTS_PER_TURN = 4096.0
OUTLIER_THRESHOLD_COUNTS = 512.0  # 45 degrees between displayed samples.
OUTLIER_CONFIRM_SAMPLES = 3
SMOOTHING_NEW_WEIGHT = 0.85
REPORT_INTERVAL_S = 0.010  # The firmware sends on a fixed 100 Hz timer.
TELEOP_MIN_CUTOFF_HZ = 1.0
TELEOP_BETA = 0.15
TELEOP_DERIVATIVE_CUTOFF_HZ = 1.0
TELEOP_RESET_GAP_S = 0.25
DEFAULT_CALIBRATION_PATH = Path(__file__).with_name("leaderarm-zero.json")
SENSOR_DIAGNOSTICS_VERSION = 1
SENSOR_DIAGNOSTIC_NAMES = {
    1: "TCA channel select failed",
    2: "I2C status read failed",
    3: "magnet not detected",
    4: "I2C angle read failed",
}


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


@dataclass(frozen=True)
class Sample:
    sequence: int
    device_ms: int
    status: int
    raw: tuple[int, int, int, int, int]
    encoder_position: int = 0
    encoder_buttons: int = 0
    encoder_click_count: int = 0
    diagnostics: tuple[int, int, int, int, int] = (0, 0, 0, 0, 0)

    @property
    def encoder_pressed(self) -> bool:
        return bool(self.encoder_buttons & 0x01)


def circular_delta(value: float, reference: float) -> float:
    """Return the shortest signed 12-bit angular difference."""
    half_turn = RAW_COUNTS_PER_TURN / 2
    return (value - reference + half_turn) % RAW_COUNTS_PER_TURN - half_turn


def raw_to_degrees(raw_value: float) -> float:
    return raw_value * 360.0 / RAW_COUNTS_PER_TURN


class SampleFilter:
    """Reject isolated jumps and lightly smooth accepted circular readings."""

    def __init__(self) -> None:
        self.filtered: list[Optional[float]] = [None] * len(SENSOR_NAMES)
        self.candidates: list[Optional[float]] = [None] * len(SENSOR_NAMES)
        self.candidate_counts = [0] * len(SENSOR_NAMES)

    def apply(self, sample: Sample) -> Sample:
        output = []
        for joint, raw_value in enumerate(sample.raw):
            filtered = self.filtered[joint]
            if filtered is None:
                self.filtered[joint] = float(raw_value)
                output.append(raw_value)
                continue

            if not sample.status & (1 << joint):
                self.candidates[joint] = None
                self.candidate_counts[joint] = 0
                output.append(round(filtered) % int(RAW_COUNTS_PER_TURN))
                continue

            delta = circular_delta(raw_value, filtered)
            if abs(delta) > OUTLIER_THRESHOLD_COUNTS:
                candidate = self.candidates[joint]
                if (
                    candidate is None
                    or abs(circular_delta(raw_value, candidate))
                    > OUTLIER_THRESHOLD_COUNTS / 2
                ):
                    self.candidates[joint] = float(raw_value)
                    self.candidate_counts[joint] = 1
                else:
                    self.candidate_counts[joint] += 1

                if self.candidate_counts[joint] < OUTLIER_CONFIRM_SAMPLES:
                    output.append(round(filtered) % int(RAW_COUNTS_PER_TURN))
                    continue

                # Several consistent large readings indicate real movement.
                filtered = float(raw_value)
            else:
                filtered = (
                    filtered + SMOOTHING_NEW_WEIGHT * delta
                ) % RAW_COUNTS_PER_TURN

            self.filtered[joint] = filtered
            self.candidates[joint] = None
            self.candidate_counts[joint] = 0
            output.append(round(filtered) % int(RAW_COUNTS_PER_TURN))

        return Sample(
            sample.sequence,
            sample.device_ms,
            sample.status,
            tuple(output),  # type: ignore[arg-type]
            sample.encoder_position,
            sample.encoder_buttons,
            sample.encoder_click_count,
            sample.diagnostics,
        )


def lowpass_alpha(cutoff_hz: float, dt: float) -> float:
    """Single-pole blend factor that puts the -3 dB point at ``cutoff_hz``."""
    time_constant = 1.0 / (2.0 * math.pi * cutoff_hz)
    return dt / (time_constant + dt)


class JointSmoother:
    """Speed-adaptive low-pass over circular readings, tuned for teleoperation.

    One fixed cutoff cannot serve both halves of the job: low enough to settle
    a held pose leaves the follower dragging behind fast motion, and high
    enough to track motion leaves sensor noise dithering the follower's servos
    while the leader is standing still. So each joint gets its own cutoff,
    raised in proportion to how fast that joint is currently moving. A still
    joint is filtered hard, and deliberate motion passes through a filter that
    has opened up to near transparency.

    Values stay floating point on the way out. Rounding a smoothed reading
    back to whole counts would reintroduce a 0.09 degree step, which is the
    dither this exists to remove.
    """

    def __init__(
        self,
        min_cutoff_hz: float = TELEOP_MIN_CUTOFF_HZ,
        beta: float = TELEOP_BETA,
        derivative_cutoff_hz: float = TELEOP_DERIVATIVE_CUTOFF_HZ,
    ) -> None:
        self.min_cutoff_hz = min_cutoff_hz
        self.beta = beta
        self.derivative_cutoff_hz = derivative_cutoff_hz
        self.smoothed: list[Optional[float]] = [None] * len(SENSOR_NAMES)
        self.speeds = [0.0] * len(SENSOR_NAMES)

    def reset(self) -> None:
        self.smoothed = [None] * len(SENSOR_NAMES)
        self.speeds = [0.0] * len(SENSOR_NAMES)

    def apply(self, raw: Sequence[float], dt: float) -> tuple[float, ...]:
        """Smooth one report given the seconds elapsed since the previous one."""
        if dt > TELEOP_RESET_GAP_S:
            # The link stalled or the device restarted. The arm can be
            # anywhere now, so pick the pose up fresh rather than sweep to it.
            self.reset()
        # A repeated or backwards device timestamp must not divide by zero.
        dt = max(dt, REPORT_INTERVAL_S / 10.0)

        output = []
        for joint, value in enumerate(raw):
            previous = self.smoothed[joint]
            if previous is None:
                self.smoothed[joint] = float(value)
                output.append(float(value))
                continue

            delta = circular_delta(value, previous)
            # Smooth the speed estimate before it sets the cutoff. Raw
            # per-sample speed is mostly noise at rest, and letting that pick
            # the cutoff would open the filter for the very jitter it targets.
            speed = self.speeds[joint]
            speed += lowpass_alpha(self.derivative_cutoff_hz, dt) * (delta / dt - speed)
            cutoff = self.min_cutoff_hz + self.beta * abs(raw_to_degrees(speed))
            smoothed = (
                previous + lowpass_alpha(cutoff, dt) * delta
            ) % RAW_COUNTS_PER_TURN

            self.smoothed[joint] = smoothed
            self.speeds[joint] = speed
            output.append(smoothed)
        return tuple(output)


def decode_report(packet: bytes) -> Sample:
    # hidapi includes the report ID on some platforms. Find the magic at offset
    # zero or one so the same program works on Linux, macOS, and Windows.
    if len(packet) >= 3 and packet[1:3] == b"AL":
        packet = packet[1:]
    elif len(packet) >= 2 and packet[:2] == b"AL":
        pass
    else:
        raise ValueError("packet has no Leader Arm magic")

    if len(packet) < REPORT_STRUCT_V4.size:
        raise ValueError("truncated protocol-v4 report")

    packet = packet[: REPORT_STRUCT_V4.size]
    magic, version, status, sequence, device_ms, *values = REPORT_STRUCT_V4.unpack(packet)
    if magic != REPORT_MAGIC:
        raise ValueError(f"unsupported report magic: 0x{magic:04x}")
    if version != PROTOCOL_VERSION:
        raise ValueError(f"unsupported report version: {version}")

    raw = tuple(values[:5])
    encoder_position = values[5]
    encoder_buttons = values[6]
    encoder_click_count = values[7]
    received_crc = values[8]
    diagnostic_bytes = values[9:12]
    diagnostic_word = diagnostic_bytes[0] | (diagnostic_bytes[1] << 8)
    diagnostics = (
        tuple(
            (diagnostic_word >> (3 * joint)) & 0x07
            for joint in range(len(SENSOR_NAMES))
        )
        if diagnostic_bytes[2] == SENSOR_DIAGNOSTICS_VERSION
        else (0, 0, 0, 0, 0)
    )

    # In firmware v4 crc16 is immediately after encoderClickCount, at byte 29.
    if crc16_ccitt(packet[:29]) != received_crc:
        raise ValueError("report CRC mismatch")

    return Sample(
        sequence,
        device_ms,
        status,
        raw,  # type: ignore[arg-type]
        encoder_position,
        encoder_buttons,
        encoder_click_count,
        diagnostics,  # type: ignore[arg-type]
    )


def parse_floats(text: str, count: int, option: str) -> tuple[float, ...]:
    try:
        values = tuple(float(value.strip()) for value in text.split(","))
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"{option} must contain numbers") from exc
    if len(values) != count:
        raise argparse.ArgumentTypeError(f"{option} requires {count} comma-separated values")
    return values


def load_zero_calibration(path: Path) -> Optional[tuple[float, ...]]:
    if not path.exists():
        return None
    try:
        payload = json.loads(path.read_text(encoding="utf-8"))
        saved = payload["zero_degrees"]
        if not isinstance(saved, dict):
            raise TypeError("zero_degrees must be an object")
        # A five-axis calibration predates the forearm-roll sensor. It cannot
        # safely supply a zero for protocol v3, so require one new calibration.
        if any(name not in saved for name in SENSOR_NAMES):
            return None
        zeros = tuple(float(saved[name]) for name in SENSOR_NAMES)
    except (KeyError, TypeError, ValueError, json.JSONDecodeError) as exc:
        raise ValueError(f"invalid calibration file {path}: {exc}") from exc
    if any(not math.isfinite(value) for value in zeros):
        raise ValueError(f"invalid calibration file {path}: zero values must be finite")
    return zeros


def save_zero_calibration(path: Path, sample: Sample) -> tuple[float, ...]:
    zeros = tuple(raw_to_degrees(raw_value) for raw_value in sample.raw)
    payload = {
        "version": 1,
        "saved_at": datetime.now().astimezone().isoformat(timespec="seconds"),
        "pose": "arm_straight_up",
        "zero_raw": dict(zip(SENSOR_NAMES, sample.raw)),
        "zero_degrees": dict(zip(SENSOR_NAMES, zeros)),
        "sources": dict(zip(SENSOR_NAMES, SENSOR_SOURCES)),
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary_path = path.with_suffix(path.suffix + ".tmp")
    temporary_path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    temporary_path.replace(path)
    return zeros


class HIDSource:
    def __init__(self, path: Optional[str] = None):
        try:
            import hid
        except ImportError as exc:
            raise RuntimeError("missing hidapi; run this script with: uv run preview.py") from exc

        candidates = [d for d in hid.enumerate() if d.get("product_string") == PRODUCT_NAME]
        if path:
            path_bytes = path.encode() if isinstance(path, str) else path
            candidates = [d for d in hid.enumerate() if d.get("path") == path_bytes]
        if not candidates:
            raise RuntimeError(f"no '{PRODUCT_NAME}' HID device found; try --list")

        self.info = candidates[0]
        self.device = hid.device()
        try:
            self.device.open_path(self.info["path"])
            self.device.set_nonblocking(False)
        except OSError as exc:
            raise RuntimeError("could not open HID device; check USB cable and OS permissions") from exc

    def read(self) -> Optional[Sample]:
        packet = bytes(self.device.read(REPORT_SIZE + 1, timeout_ms=100))
        if not packet:
            return None
        return decode_report(packet)

    def close(self) -> None:
        self.device.close()


class DemoSource:
    def __init__(self):
        self.sequence = 0
        self.started = time.monotonic()

    def read(self) -> Sample:
        elapsed = time.monotonic() - self.started
        # Five physical v4 sensor readings. The last two are the differential
        # wrist sensors, not already-decoupled wrist axes.
        degrees = (
            (elapsed * 18) % 360,
            50 + 25 * math.sin(elapsed * 0.7),
            40 + 35 * math.sin(elapsed * 0.9 + 0.8),
            25 * math.sin(elapsed * 1.1) + 20 * math.sin(elapsed * 0.6),
            25 * math.sin(elapsed * 1.1) - 20 * math.sin(elapsed * 0.6),
        )
        raw = tuple(round((value % 360) / 360 * 4095) for value in degrees)
        encoder_position = round(elapsed * 8)
        encoder_pressed = int(elapsed % 4 < 0.35)
        encoder_click_count = int(elapsed // 4)
        sample = Sample(
            self.sequence,
            round(elapsed * 1000),
            0x1F,
            raw,  # type: ignore[arg-type]
            encoder_position,
            encoder_pressed,
            encoder_click_count,
        )
        self.sequence += 1
        time.sleep(0.01)
        return sample

    def close(self) -> None:
        pass


def sensor_angles(
    raw: Sequence[float], zeros: Sequence[float], signs: Sequence[float]
) -> tuple[float, ...]:
    angles = tuple(
        (
            (raw_to_degrees(value) - zero + 180.0) % 360.0 - 180.0
        )
        * sign
        for value, zero, sign in zip(raw, zeros, signs)
    )
    return angles  # type: ignore[return-value]


def differential_to_joint_angles(sensor_degrees: Sequence[float]) -> tuple[float, ...]:
    """Convert the five physical sensor angles into the viewer's six-joint pose.

    The v4 firmware exposes two differential-wrist sensor angles but does not
    define their mechanical sign convention. This uses the conventional
    symmetric differential mapping:

        wrist_pitch = (differential_1 + differential_2) / 2
        wrist_roll  = (differential_1 - differential_2) / 2

    There is no separate forearm-roll sensor in firmware v4, so forearm_roll
    is displayed as zero. If your wrist moves in the wrong direction, swap or
    negate differential_1/differential_2 via --invert.
    """
    base, shoulder, elbow, differential_1, differential_2 = sensor_degrees
    wrist_pitch = (differential_1 + differential_2) / 2.0
    wrist_roll = (differential_1 - differential_2) / 2.0
    return base, shoulder, elbow, 0.0, wrist_pitch, wrist_roll


def cross(a: Sequence[float], b: Sequence[float]) -> tuple[float, float, float]:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def rotate_about_axis(
    vector: Sequence[float], axis: Sequence[float], angle: float
) -> tuple[float, float, float]:
    """Rotate ``vector`` around a unit ``axis`` using Rodrigues' formula."""
    cosine = math.cos(angle)
    sine = math.sin(angle)
    axis_cross_vector = cross(axis, vector)
    axis_dot_vector = sum(a * v for a, v in zip(axis, vector))
    return tuple(
        v * cosine + c * sine + a * axis_dot_vector * (1.0 - cosine)
        for v, c, a in zip(vector, axis_cross_vector, axis)
    )  # type: ignore[return-value]


def arm_geometry(
    angles: Sequence[float], lengths: Sequence[float]
) -> tuple[list[tuple[float, float, float]], tuple[float, float, float]]:
    """Return link points plus a wrist-roll marker direction."""
    base, shoulder, elbow, forearm_roll, wrist_pitch, wrist_roll = map(
        math.radians, angles
    )
    radial = (math.cos(base), math.sin(base), 0.0)
    vertical = (0.0, 0.0, 1.0)
    points = [(0.0, 0.0, 0.0)]
    radius = 0.0
    height = 0.0
    # The saved zero pose is the arm pointing straight up.
    pitch = math.pi / 2
    for joint_angle, link_length in zip((shoulder, elbow), lengths[:2]):
        pitch += joint_angle
        radius += link_length * math.cos(pitch)
        height += link_length * math.sin(pitch)
        points.append((radius * math.cos(base), radius * math.sin(base), height))

    forearm_axis = tuple(
        r * math.cos(pitch) + z * math.sin(pitch)
        for r, z in zip(radial, vertical)
    )
    in_plane_bend = tuple(
        -r * math.sin(pitch) + z * math.cos(pitch)
        for r, z in zip(radial, vertical)
    )
    rolled_bend = rotate_about_axis(in_plane_bend, forearm_axis, forearm_roll)
    hand_axis = tuple(
        f * math.cos(wrist_pitch) + bend * math.sin(wrist_pitch)
        for f, bend in zip(forearm_axis, rolled_bend)
    )
    hand_length = lengths[2]
    wrist = points[-1]
    points.append(
        tuple(
            value + hand_length * direction
            for value, direction in zip(wrist, hand_axis)
        )
    )

    wrist_pitch_axis = cross(forearm_axis, rolled_bend)
    marker_direction = rotate_about_axis(wrist_pitch_axis, hand_axis, wrist_roll)
    return points, marker_direction


def arm_points(
    angles: Sequence[float], lengths: Sequence[float]
) -> list[tuple[float, float, float]]:
    return arm_geometry(angles, lengths)[0]


def list_devices() -> int:
    try:
        import hid
    except ImportError:
        print("missing hidapi; run this script with: uv run preview.py", file=sys.stderr)
        return 2
    devices = [device for device in hid.enumerate() if device.get("product_string") == PRODUCT_NAME]
    if not devices:
        print(f"No '{PRODUCT_NAME}' HID devices visible.")
    for device in devices:
        path = device["path"]
        display_path = path.decode(errors="replace") if isinstance(path, bytes) else path
        print(
            f"{PRODUCT_NAME}: vid=0x{device['vendor_id']:04x} pid=0x{device['product_id']:04x} "
            f"path={display_path}"
        )
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Leader Arm HID logger and 3D viewer")
    parser.add_argument("--demo", action="store_true", help="use animated test data instead of USB")
    parser.add_argument("--list", action="store_true", help="list matching HID devices and exit")
    parser.add_argument("--path", help="exact HID path from --list when multiple arms are connected")
    parser.add_argument("--log", type=Path, help="CSV path (default: timestamped file in current directory)")
    parser.add_argument("--no-log", action="store_true", help="do not write a CSV log")
    parser.add_argument(
        "--zeros",
        help="five physical sensor zero offsets in degrees (overrides the saved calibration)",
    )
    parser.add_argument(
        "--calibration",
        type=Path,
        default=DEFAULT_CALIBRATION_PATH,
        help=f"zero-position file (default: {DEFAULT_CALIBRATION_PATH})",
    )
    parser.add_argument(
        "--invert",
        default="1,1,1,1,1",
        help="five physical sensor signs, e.g. 1,-1,1,1,-1",
    )
    parser.add_argument("--lengths", default="160,140,90", help="upper-arm, forearm, hand lengths")
    return parser


def main() -> int:
    args = build_parser().parse_args()
    if args.list:
        return list_devices()

    calibration_path = args.calibration.expanduser().resolve()
    calibration_loaded = False
    try:
        if args.zeros is not None:
            zeros = list(parse_floats(args.zeros, len(SENSOR_NAMES), "--zeros"))
        else:
            saved_zeros = load_zero_calibration(calibration_path)
            if saved_zeros is not None:
                zeros = list(saved_zeros)
                calibration_loaded = True
            else:
                zeros = [0.0] * len(SENSOR_NAMES)
        signs = parse_floats(args.invert, len(SENSOR_NAMES), "--invert")
        lengths = parse_floats(args.lengths, 3, "--lengths")
        if any(sign not in (-1.0, 1.0) for sign in signs):
            raise argparse.ArgumentTypeError("--invert values must be 1 or -1")
        if any(length <= 0 for length in lengths):
            raise argparse.ArgumentTypeError("--lengths values must be positive")
    except (argparse.ArgumentTypeError, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2

    if calibration_loaded:
        print(f"Loaded straight-up zero from {calibration_path}")

    try:
        import matplotlib.pyplot as plt
        from matplotlib.widgets import Button
    except ImportError as exc:
        print(
            "could not import matplotlib; run this script with uv so its declared "
            f"dependencies are isolated: uv run preview.py\nDetails: {exc}",
            file=sys.stderr,
        )
        return 2

    try:
        source = DemoSource() if args.demo else HIDSource(args.path)
    except RuntimeError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1

    log_file = None
    writer = None
    if not args.no_log:
        log_path = args.log or Path(f"leaderarm-{datetime.now():%Y%m%d-%H%M%S}.csv")
        log_file = log_path.open("w", newline="", encoding="utf-8")
        writer = csv.writer(log_file)
        header = [
            "host_time",
            "sequence",
            "device_ms",
            "status_hex",
            "encoder_position",
            "encoder_pressed",
            "encoder_click_count",
        ]
        header += [f"{name}_raw" for name in SENSOR_NAMES]
        header += [f"{name}_deg" for name in SENSOR_NAMES]
        header += [f"{name}_derived_deg" for name in JOINT_NAMES]
        header += [f"p{point}_{axis}" for point in range(4) for axis in "xyz"]
        writer.writerow(header)
        print(f"Logging to {log_path.resolve()}")

    sample_filter = SampleFilter()
    latest_sample: Optional[Sample] = None
    calibration_message = (
        f"Zero loaded: {calibration_path.name}"
        if calibration_loaded
        else "Place arm straight up, then click Set Straight-Up Zero"
    )

    reach = sum(lengths) * 1.08
    fig = plt.figure("Leader Arm Preview", figsize=(9, 7))
    fig.subplots_adjust(bottom=0.14)
    ax = fig.add_subplot(111, projection="3d")
    ax.set(xlim=(-reach, reach), ylim=(-reach, reach), zlim=(-reach * 0.4, reach))
    ax.set_xlabel("X")
    ax.set_ylabel("Y")
    ax.set_zlabel("Z")
    ax.set_box_aspect((2, 2, 1.4))
    ax.view_init(elev=24, azim=42)
    line, = ax.plot([], [], [], "o-", linewidth=4, markersize=7, color="#176b87")
    roll_marker, = ax.plot([], [], [], linewidth=3, color="#d1495b")
    status_text = ax.text2D(0.02, 0.97, "Waiting for data", transform=ax.transAxes, va="top")
    zero_button_axes = fig.add_axes((0.36, 0.025, 0.28, 0.055))
    zero_button = Button(zero_button_axes, "Set Straight-Up Zero")

    def set_straight_up_zero(_event) -> None:
        nonlocal calibration_message
        if latest_sample is None:
            calibration_message = "Zero not saved: waiting for a sensor report"
        elif (latest_sample.status & 0x1F) != 0x1F:
            calibration_message = "Zero not saved: every sensor must be valid"
        else:
            try:
                zeros[:] = save_zero_calibration(calibration_path, latest_sample)
            except OSError as exc:
                calibration_message = f"Could not save zero: {exc}"
            else:
                calibration_message = f"Straight-up zero saved: {calibration_path.name}"
                print(f"Saved straight-up zero to {calibration_path}")
        fig.canvas.draw_idle()

    zero_button.on_clicked(set_straight_up_zero)

    def update(_frame: int):
        nonlocal latest_sample
        try:
            sample = source.read()
            if sample is None:
                return line, roll_marker, status_text
            sample = sample_filter.apply(sample)
            latest_sample = sample
            sensor_degrees = sensor_angles(sample.raw, zeros, signs)
            angles = differential_to_joint_angles(sensor_degrees)
            points, roll_direction = arm_geometry(angles, lengths)
            xs, ys, zs = zip(*points)
            line.set_data_3d(xs, ys, zs)

            # A short radial marker at the tool tip makes wrist roll visible.
            tip = points[-1]
            width = min(lengths) * 0.25
            direction = tuple(width * value for value in roll_direction)
            ends = [tuple(t - d for t, d in zip(tip, direction)), tuple(t + d for t, d in zip(tip, direction))]
            roll_marker.set_data_3d([ends[0][0], ends[1][0]], [ends[0][1], ends[1][1]], [ends[0][2], ends[1][2]])

            invalid = []
            for index, name in enumerate(SENSOR_NAMES):
                if sample.status & (1 << index):
                    continue
                reason = SENSOR_DIAGNOSTIC_NAMES.get(sample.diagnostics[index])
                invalid.append(f"{name} ({reason})" if reason else name)
            state = "OK" if not invalid else "Invalid: " + ", ".join(invalid)
            sensor_text = "  ".join(
                f"{name}[{sensor_source}]: {angle:6.1f}"
                for name, sensor_source, angle in zip(SENSOR_NAMES, SENSOR_SOURCES, sensor_degrees)
            )
            joint_text = (
                f"derived wrist_pitch: {angles[4]:6.1f}  "
                f"wrist_roll: {angles[5]:6.1f}"
            )
            encoder_text = (
                f"aux encoder: {sample.encoder_position:+d} counts | "
                f"switch: {'DOWN' if sample.encoder_pressed else 'up'} | "
                f"clicks: {sample.encoder_click_count}"
            )
            status_text.set_text(
                f"seq {sample.sequence} | {state}\n{sensor_text}\n{joint_text}\n"
                f"{encoder_text}\n{calibration_message}"
            )

            if writer:
                row = [
                    datetime.now().isoformat(timespec="milliseconds"),
                    sample.sequence,
                    sample.device_ms,
                    f"0x{sample.status:02x}",
                    sample.encoder_position,
                    int(sample.encoder_pressed),
                    sample.encoder_click_count,
                ]
                row += list(sample.raw) + [f"{angle:.4f}" for angle in sensor_degrees]
                row += [f"{angle:.4f}" for angle in angles]
                row += [f"{coordinate:.4f}" for point in points for coordinate in point]
                writer.writerow(row)
                log_file.flush()
        except ValueError as exc:
            status_text.set_text(f"Bad HID report: {exc}")
        return line, roll_marker, status_text

    from matplotlib.animation import FuncAnimation

    animation = FuncAnimation(fig, update, interval=20, blit=False, cache_frame_data=False)
    try:
        plt.show()
    finally:
        # Keep a reference until pyplot exits; otherwise Matplotlib may collect it.
        _ = (animation, zero_button)
        source.close()
        if log_file:
            log_file.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
