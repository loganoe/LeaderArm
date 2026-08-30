#!/usr/bin/env python3
# /// script
# requires-python = ">=3.10"
# dependencies = [
#   "aiohttp>=3.11",
#   "hidapi>=0.14.0",
# ]
# ///
"""Serve Leader Arm data to local programs over HTTP and WebSocket.

Run the server:
    uv run server.py

Open the built-in browser preview too:
    uv run server.py --preview

Read the latest snapshot:
    curl http://127.0.0.1:8765/api/latest

For low-latency continuous data, connect a WebSocket client to:
    ws://127.0.0.1:8765/api/stream

The WebSocket keeps only the newest pending report per client, so a slow
consumer receives fresh data instead of accumulating latency.

Optional teleoperation smoothing filters each joint in proportion to how still
it is, so a follower holds a pose without dithering yet still tracks deliberate
motion within about one report. It is off unless --smoothing is passed, and can
be turned on, off, or retuned mid-stream without restarting or dropping clients:

    curl http://127.0.0.1:8765/api/smoothing
    curl -X POST http://127.0.0.1:8765/api/smoothing \\
        -H 'Content-Type: application/json' -d '{"enabled":true,"beta":0.2}'

The preview page has the same controls, which is the easy way to compare the
two while holding the arm.

Each API sample also includes ``joystick.raw`` (12-bit VRx/VRy readings),
``joystick.normalized`` (approximately -1..1), ``joystick.pressed``, and
``joystick.valid``. The five arm sensors are base, shoulder, elbow, diff_1,
and diff_2; all are AS5600 I2C readings.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import logging
import math
import signal
import struct
import time
import webbrowser
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Sequence

from aiohttp import WSMsgType, web

from preview import (
    DEFAULT_CALIBRATION_PATH,
    HIDSource,
    REPORT_INTERVAL_S,
    SENSOR_DIAGNOSTIC_NAMES,
    SENSOR_DIAGNOSTICS_VERSION,
    Sample,
    SampleFilter,
    TELEOP_BETA,
    TELEOP_MIN_CUTOFF_HZ,
    JointSmoother,
    crc16_ccitt,
    parse_floats,
    sensor_angles,
)


DEVICE_CLOCK_MODULUS = 1 << 32  # The device stamps reports with uint32 millis.
JOYSTICK_FEATURE_MAGIC = 0x4A53
JOYSTICK_FEATURE_VERSION = 1
JOYSTICK_FEATURE_REPORT_ID = 8
JOYSTICK_FEATURE_STRUCT = struct.Struct("<HBHHBH")
JOYSTICK_FEATURE_SIZE = JOYSTICK_FEATURE_STRUCT.size
JOYSTICK_RAW_MAX = 4095.0
ARM_REPORT_MAGIC = 0x4C41
ARM_PROTOCOL_VERSION = 4
ARM_REPORT_STRUCT = struct.Struct("<HBBII5HiBHH3B")
ARM_REPORT_SIZE = ARM_REPORT_STRUCT.size
ARM_REPORT_CRC_OFFSET = struct.calcsize("<HBBII5HiBH")
JOINT_NAMES = ("base", "shoulder", "elbow", "diff_1", "diff_2")
NOMINAL_STATUS = (1 << len(JOINT_NAMES)) - 1

LOGGER = logging.getLogger(__name__)


@dataclass(frozen=True)
class JoystickState:
    x: int = 0
    y: int = 0
    pressed: bool = False
    valid: bool = False


def decode_arm_report(packet: bytes) -> Sample:
    """Decode the five-sensor protocol-v4 input report."""
    magic_bytes = struct.pack("<H", ARM_REPORT_MAGIC)
    if len(packet) >= ARM_REPORT_SIZE + 1 and packet[1:3] == magic_bytes:
        packet = packet[1 : ARM_REPORT_SIZE + 1]
    elif len(packet) >= ARM_REPORT_SIZE and packet[:2] == magic_bytes:
        packet = packet[:ARM_REPORT_SIZE]
    else:
        raise ValueError("packet has no Leader Arm magic")

    magic, version, status, sequence, device_ms, *values = (
        ARM_REPORT_STRUCT.unpack(packet)
    )
    if magic != ARM_REPORT_MAGIC:
        raise ValueError(f"unsupported report magic: 0x{magic:04x}")
    if version != ARM_PROTOCOL_VERSION:
        raise ValueError(
            f"unsupported arm protocol: {version}; flash protocol-v4 firmware"
        )

    received_crc = values[8]
    diagnostic_bytes = values[9:12]
    diagnostic_word = diagnostic_bytes[0] | (diagnostic_bytes[1] << 8)
    diagnostics = (
        tuple(
            (diagnostic_word >> (3 * joint)) & 0x07
            for joint in range(len(JOINT_NAMES))
        )
        if diagnostic_bytes[2] == SENSOR_DIAGNOSTICS_VERSION
        else (0, 0, 0, 0, 0)
    )
    if crc16_ccitt(packet[:ARM_REPORT_CRC_OFFSET]) != received_crc:
        raise ValueError("arm report CRC mismatch")
    return Sample(
        sequence,
        device_ms,
        status & 0x1F,
        tuple(values[:5]),  # type: ignore[arg-type]
        values[5],
        values[6],
        values[7],
        diagnostics,  # type: ignore[arg-type]
    )


def decode_joystick_feature(packet: bytes) -> JoystickState:
    """Decode the firmware's HID feature report.

    hidapi includes the report ID on some platforms and omits it on others,
    so accept either form just like preview.py does for input reports.
    """
    magic_bytes = struct.pack("<H", JOYSTICK_FEATURE_MAGIC)
    if (
        len(packet) >= JOYSTICK_FEATURE_SIZE + 1
        and packet[0] == JOYSTICK_FEATURE_REPORT_ID
        and packet[1:3] == magic_bytes
    ):
        packet = packet[1 : JOYSTICK_FEATURE_SIZE + 1]
    elif len(packet) >= JOYSTICK_FEATURE_SIZE and packet[:2] == magic_bytes:
        packet = packet[:JOYSTICK_FEATURE_SIZE]
    else:
        raise ValueError("feature report has no joystick magic")

    magic, version, x, y, buttons, received_crc = JOYSTICK_FEATURE_STRUCT.unpack(
        packet
    )
    if magic != JOYSTICK_FEATURE_MAGIC:
        raise ValueError(f"unsupported joystick magic: 0x{magic:04x}")
    if version != JOYSTICK_FEATURE_VERSION:
        raise ValueError(f"unsupported joystick version: {version}")
    if crc16_ccitt(packet[:-2]) != received_crc:
        raise ValueError("joystick feature CRC mismatch")
    return JoystickState(x, y, bool(buttons & 0x01), True)


class HIDSourceWithJoystick(HIDSource):
    """Read the arm input report plus the separate joystick feature report."""

    def read(self) -> Optional[tuple[Sample, JoystickState]]:
        packet = bytes(self.device.read(ARM_REPORT_SIZE + 1, timeout_ms=100))
        if not packet:
            return None
        sample = decode_arm_report(packet)

        # A missing or unsupported feature report does not invalidate the arm
        # sample; expose it as joystick.valid == false.
        try:
            feature = bytes(
                self.device.get_feature_report(
                    JOYSTICK_FEATURE_REPORT_ID, JOYSTICK_FEATURE_SIZE + 1
                )
            )
            joystick = decode_joystick_feature(feature)
        except (OSError, TypeError, ValueError):
            joystick = JoystickState()
        return sample, joystick


def normalized_joystick_axis(raw: int, valid: bool) -> Optional[float]:
    if not valid:
        return None
    return raw / (JOYSTICK_RAW_MAX / 2.0) - 1.0


def load_zero_calibration(path: Path) -> Optional[tuple[float, ...]]:
    """Load calibration only when it matches the five-sensor layout."""
    if not path.exists():
        return None
    try:
        payload = json.loads(path.read_text(encoding="utf-8"))
        saved = payload["zero_degrees"]
        if not isinstance(saved, dict):
            raise TypeError("zero_degrees must be an object")
        if any(name not in saved for name in JOINT_NAMES):
            return None
        zeros = tuple(float(saved[name]) for name in JOINT_NAMES)
    except (KeyError, TypeError, ValueError, json.JSONDecodeError) as exc:
        raise ValueError(f"invalid calibration file {path}: {exc}") from exc
    if any(not math.isfinite(value) for value in zeros):
        raise ValueError(f"invalid calibration file {path}: zero values must be finite")
    return zeros


def preview_points(
    angles: Sequence[float], lengths: Sequence[float]
) -> list[tuple[float, float, float]]:
    """Draw the three directly measured joints without guessing diff math."""
    base, shoulder, elbow = map(math.radians, angles[:3])
    points = [(0.0, 0.0, 0.0)]
    radius = 0.0
    height = 0.0
    pitch = math.pi / 2
    for joint_angle, link_length in zip((shoulder, elbow, 0.0), lengths):
        pitch += joint_angle
        radius += link_length * math.cos(pitch)
        height += link_length * math.sin(pitch)
        points.append((radius * math.cos(base), radius * math.sin(base), height))
    return points


PREVIEW_HTML = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Leader Arm Server Preview</title>
<style>
  :root { color-scheme: dark; font-family: system-ui, sans-serif; }
  body { margin: 0; background: #101820; color: #e9f1f7; display: grid;
         grid-template-rows: auto 1fr auto; min-height: 100vh; }
  header, footer { padding: 12px 18px; background: #16232e; }
  header { display: flex; justify-content: space-between; gap: 16px;
           align-items: center; flex-wrap: wrap; }
  #controls { display: flex; gap: 14px; align-items: center; font-size: 14px; }
  #controls label { display: flex; gap: 5px; align-items: center; }
  #controls input[type=number] { width: 62px; background: #101820; color: inherit;
           border: 1px solid #314454; border-radius: 4px; padding: 2px 4px; }
  #state { color: #f4c95d; }
  canvas { width: 100%; height: 100%; min-height: 480px; }
  footer { white-space: pre-wrap; font: 14px ui-monospace, monospace; }
</style>
</head>
<body>
<header>
<strong>Leader Arm</strong>
<span id="controls">
  <label><input type="checkbox" id="enabled"> smoothing</label>
  <label>min cutoff <input type="number" id="min_cutoff_hz" step="0.1" min="0.1"> Hz</label>
  <label>beta <input type="number" id="beta" step="0.05" min="0"></label>
</span>
<span id="state">connecting</span>
</header>
<canvas id="view"></canvas>
<footer id="data">Waiting for reports…</footer>
<script>
const canvas = document.getElementById('view');
const ctx = canvas.getContext('2d');
const state = document.getElementById('state');
const data = document.getElementById('data');
let latest = null;

function resize() {
  const scale = devicePixelRatio || 1;
  canvas.width = Math.floor(canvas.clientWidth * scale);
  canvas.height = Math.floor(canvas.clientHeight * scale);
  ctx.setTransform(scale, 0, 0, scale, 0, 0);
  draw();
}

function draw() {
  const w = canvas.clientWidth, h = canvas.clientHeight;
  ctx.clearRect(0, 0, w, h);
  if (!latest) return;
  const points = latest.points;
  const extent = Math.max(1, ...points.flatMap(p => p.map(Math.abs)));
  const scale = Math.min(w, h) * 0.38 / extent;
  const project = ([x, y, z]) => [
    w / 2 + (x - y) * 0.65 * scale,
    h * 0.82 - z * scale + (x + y) * 0.18 * scale
  ];

  ctx.strokeStyle = '#314454'; ctx.lineWidth = 1;
  ctx.beginPath(); ctx.moveTo(0, h * 0.82); ctx.lineTo(w, h * 0.82); ctx.stroke();
  const projected = points.map(project);
  ctx.strokeStyle = '#3dc1d3'; ctx.lineWidth = 7; ctx.lineJoin = 'round';
  ctx.beginPath(); ctx.moveTo(...projected[0]);
  for (const point of projected.slice(1)) ctx.lineTo(...point);
  ctx.stroke();
  ctx.fillStyle = '#f4c95d';
  for (const [x, y] of projected) {
    ctx.beginPath(); ctx.arc(x, y, 7, 0, Math.PI * 2); ctx.fill();
  }

  const degrees = Object.entries(latest.degrees)
    .map(([name, value]) => `${name}=${value.toFixed(1)}°`).join('  ');
  const encoder = latest.encoder;
  data.textContent = `${degrees}\nencoder=${encoder.position} ` +
    `(Δ${encoder.delta >= 0 ? '+' : ''}${encoder.delta})  ` +
    `switch=${encoder.pressed ? 'DOWN' : 'up'}  clicks=${encoder.click_count}`;
}

function connect() {
  const protocol = location.protocol === 'https:' ? 'wss:' : 'ws:';
  const socket = new WebSocket(`${protocol}//${location.host}/api/stream`);
  socket.onopen = () => { state.textContent = 'live'; state.style.color = '#72d572'; };
  socket.onmessage = event => { latest = JSON.parse(event.data); draw(); };
  socket.onclose = () => {
    state.textContent = 'reconnecting'; state.style.color = '#f4c95d';
    setTimeout(connect, 750);
  };
  socket.onerror = () => socket.close();
}
const controls = ['enabled', 'min_cutoff_hz', 'beta']
  .map(name => [name, document.getElementById(name)]);

function showSmoothing(settings) {
  for (const [name, input] of controls) {
    if (input === document.activeElement) continue;
    if (input.type === 'checkbox') input.checked = settings[name];
    else input.value = settings[name];
  }
}

async function pushSmoothing() {
  const body = Object.fromEntries(controls.map(([name, input]) =>
    [name, input.type === 'checkbox' ? input.checked : Number(input.value)]));
  const response = await fetch('/api/smoothing', {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify(body)
  });
  const result = await response.json();
  // A rejected change returns the settings still in force, so the inputs
  // snap back rather than showing a value the server never accepted.
  showSmoothing(response.ok ? result : result.smoothing);
}

for (const [, input] of controls) input.addEventListener('change', pushSmoothing);
fetch('/api/smoothing').then(response => response.json()).then(showSmoothing);
addEventListener('resize', resize); resize(); connect();
</script>
</body>
</html>
"""


class BroadcastState:
    def __init__(self) -> None:
        self.latest: Optional[dict] = None
        self.latest_json: Optional[str] = None
        self.connected = False
        self.error: Optional[str] = None
        self.subscribers: set[asyncio.Queue[str]] = set()

    def publish(self, payload: dict) -> None:
        encoded = json.dumps(payload, separators=(",", ":"))
        self.latest = payload
        self.latest_json = encoded
        for queue in tuple(self.subscribers):
            if queue.full():
                try:
                    queue.get_nowait()
                except asyncio.QueueEmpty:
                    pass
            queue.put_nowait(encoded)

    def subscribe(self) -> asyncio.Queue[str]:
        queue: asyncio.Queue[str] = asyncio.Queue(maxsize=1)
        self.subscribers.add(queue)
        return queue

    def unsubscribe(self, queue: asyncio.Queue[str]) -> None:
        self.subscribers.discard(queue)


class SmoothingControl:
    """Smoothing settings the API can change while the sensor loop runs.

    Handlers and the sensor loop share one event loop, so a request mutating
    these values can never land midway through building a report.
    """

    def __init__(self, enabled: bool, min_cutoff_hz: float, beta: float) -> None:
        self.enabled = enabled
        self.smoother = JointSmoother(min_cutoff_hz, beta)

    def reset(self) -> None:
        self.smoother.reset()

    def apply(self, raw: Sequence[float], dt: float) -> Sequence[float]:
        return self.smoother.apply(raw, dt) if self.enabled else raw

    def settings(self) -> dict:
        return {
            "enabled": self.enabled,
            "min_cutoff_hz": self.smoother.min_cutoff_hz,
            "beta": self.smoother.beta,
        }

    def update(self, changes: dict) -> dict:
        if changes.get("enabled") and not self.enabled:
            # Pick the pose up fresh. Held state from whenever smoothing was
            # last on would sweep the follower in from a stale position.
            self.smoother.reset()
        self.enabled = changes.get("enabled", self.enabled)
        self.smoother.min_cutoff_hz = changes.get(
            "min_cutoff_hz", self.smoother.min_cutoff_hz
        )
        self.smoother.beta = changes.get("beta", self.smoother.beta)
        return self.settings()


def validated_smoothing_changes(body: object) -> dict:
    """Check a partial settings body, rejecting it whole if anything is wrong.

    Raises ValueError so a bad request cannot leave settings half applied.
    """
    if not isinstance(body, dict):
        raise ValueError("body must be a JSON object")
    unknown = set(body) - {"enabled", "min_cutoff_hz", "beta"}
    if unknown:
        raise ValueError(f"unknown field(s): {', '.join(sorted(unknown))}")

    changes: dict = {}
    if "enabled" in body:
        if not isinstance(body["enabled"], bool):
            raise ValueError("enabled must be true or false")
        changes["enabled"] = body["enabled"]
    for name in ("min_cutoff_hz", "beta"):
        if name not in body:
            continue
        value = body[name]
        # bool is a subclass of int, so it would pass a bare number check.
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"{name} must be a number")
        if not math.isfinite(value):
            raise ValueError(f"{name} must be finite")
        changes[name] = float(value)

    if "min_cutoff_hz" in changes and changes["min_cutoff_hz"] <= 0.0:
        raise ValueError("min_cutoff_hz must be greater than zero")
    if "beta" in changes and changes["beta"] < 0.0:
        raise ValueError("beta must not be negative")
    return changes


def signed_counter_delta(current: int, previous: int, bits: int) -> int:
    modulus = 1 << bits
    half = modulus >> 1
    return (current - previous + half) % modulus - half


def device_interval_seconds(current_ms: int, previous_ms: Optional[int]) -> float:
    """Seconds between two reports according to the device's own clock.

    The firmware stamps reports on a fixed timer, so its clock measures the
    interval more honestly than host arrival times, which jitter with USB
    scheduling and thread hand-offs. A dropped report shows up here as one
    longer step, which is exactly what the smoother needs to stay
    time-consistent instead of lurching.
    """
    if previous_ms is None:
        return REPORT_INTERVAL_S
    return ((current_ms - previous_ms) % DEVICE_CLOCK_MODULUS) / 1000.0


def make_payload(
    sample: Sample,
    smoothed: Sequence[float],
    zeros: Sequence[float],
    signs: Sequence[float],
    lengths: Sequence[float],
    previous_position: Optional[int],
    previous_click_count: Optional[int],
    joystick: Optional[JoystickState] = None,
    encoder_sign: int = 1,
) -> dict:
    joystick = joystick or JoystickState()
    angles = sensor_angles(smoothed, zeros, signs)
    points = preview_points(angles, lengths)
    position_delta = (
        0
        if previous_position is None
        else encoder_sign * signed_counter_delta(
            sample.encoder_position, previous_position, 32
        )
    )
    click_delta = (
        0
        if previous_click_count is None
        else (sample.encoder_click_count - previous_click_count) % (1 << 16)
    )
    return {
        "type": "leaderarm.sample.v2",
        "host_time_ns": time.time_ns(),
        "sequence": sample.sequence,
        "device_ms": sample.device_ms,
        "status": sample.status,
        "valid": {
            name: bool(sample.status & (1 << index))
            for index, name in enumerate(JOINT_NAMES)
        },
        "raw": dict(zip(JOINT_NAMES, sample.raw)),
        "degrees": dict(zip(JOINT_NAMES, angles)),
        "points": points,
        "encoder": {
            "position": encoder_sign * sample.encoder_position,
            "delta": position_delta,
            "pressed": sample.encoder_pressed,
            "click_count": sample.encoder_click_count,
            "clicks": click_delta,
        },
        "joystick": {
            "valid": joystick.valid,
            "raw": {"x": joystick.x, "y": joystick.y},
            "normalized": {
                "x": normalized_joystick_axis(joystick.x, joystick.valid),
                "y": normalized_joystick_axis(joystick.y, joystick.valid),
            },
            "pressed": joystick.pressed,
        },
    }


async def sensor_loop(
    state: BroadcastState,
    path: Optional[str],
    zeros: Sequence[float],
    signs: Sequence[float],
    lengths: Sequence[float],
    smoothing: SmoothingControl,
    encoder_sign: int,
) -> None:
    source: Optional[HIDSourceWithJoystick] = None
    filter_ = SampleFilter()
    previous_position: Optional[int] = None
    previous_click_count: Optional[int] = None
    previous_device_ms: Optional[int] = None
    last_sensor_error: Optional[tuple[int, tuple[int, ...]]] = None
    try:
        while True:
            if source is None:
                try:
                    source = await asyncio.to_thread(HIDSourceWithJoystick, path)
                except RuntimeError as exc:
                    LOGGER.error("Leader Arm connection error: %s", exc)
                    state.connected = False
                    state.error = str(exc)
                    await asyncio.sleep(1)
                    continue
                filter_ = SampleFilter()
                smoothing.reset()
                previous_position = None
                previous_click_count = None
                previous_device_ms = None
                last_sensor_error = None
                state.connected = True
                state.error = None

            try:
                result = await asyncio.to_thread(source.read)
            except (OSError, ValueError) as exc:
                LOGGER.error("Leader Arm HID read error: %s", exc)
                state.connected = False
                state.error = str(exc)
                await asyncio.to_thread(source.close)
                source = None
                await asyncio.sleep(0.25)
                continue
            if result is None:
                continue
            sample, joystick = result

            if sample.status != NOMINAL_STATUS:
                invalid_indices = tuple(
                    index
                    for index in range(len(JOINT_NAMES))
                    if not sample.status & (1 << index)
                )
                error_signature = (
                    sample.status,
                    tuple(sample.diagnostics[index] for index in invalid_indices),
                )
                if error_signature != last_sensor_error:
                    details = []
                    for index in invalid_indices:
                        code = sample.diagnostics[index]
                        reason = SENSOR_DIAGNOSTIC_NAMES.get(
                            code,
                            "no diagnostic detail"
                            if code == 0
                            else f"unknown diagnostic code {code}",
                        )
                        details.append(f"{JOINT_NAMES[index]} ({reason})")
                    LOGGER.error(
                        "Non-nominal sensor status 0x%02x at sequence %d; "
                        "affected joint(s): %s",
                        sample.status,
                        sample.sequence,
                        ", ".join(details),
                    )
                last_sensor_error = error_signature
            elif last_sensor_error is not None:
                LOGGER.info(
                    "Leader Arm sensor reads nominal again at sequence %d",
                    sample.sequence,
                )
                last_sensor_error = None

            sample = filter_.apply(sample)
            smoothed = smoothing.apply(
                sample.raw,
                device_interval_seconds(sample.device_ms, previous_device_ms),
            )
            payload = make_payload(
                sample,
                smoothed,
                zeros,
                signs,
                lengths,
                previous_position,
                previous_click_count,
                joystick,
                encoder_sign,
            )
            previous_position = sample.encoder_position
            previous_click_count = sample.encoder_click_count
            previous_device_ms = sample.device_ms
            state.publish(payload)
    finally:
        if source is not None:
            await asyncio.to_thread(source.close)


def cors_headers() -> dict[str, str]:
    return {
        "Access-Control-Allow-Origin": "*",
        "Access-Control-Allow-Methods": "GET, POST, OPTIONS",
        "Access-Control-Allow-Headers": "Content-Type",
        "Cache-Control": "no-store",
    }


async def latest_handler(request: web.Request) -> web.Response:
    state: BroadcastState = request.app["leaderarm_state"]
    if state.latest_json is None:
        return web.json_response(
            {"connected": state.connected, "error": state.error, "sample": None},
            status=503,
            headers=cors_headers(),
        )
    return web.Response(
        text=state.latest_json,
        content_type="application/json",
        headers=cors_headers(),
    )


async def health_handler(request: web.Request) -> web.Response:
    state: BroadcastState = request.app["leaderarm_state"]
    return web.json_response(
        {
            "connected": state.connected,
            "has_sample": state.latest is not None,
            "clients": len(state.subscribers),
            "error": state.error,
            "smoothing": request.app["leaderarm_smoothing"].settings(),
        },
        headers=cors_headers(),
    )


async def stream_handler(request: web.Request) -> web.WebSocketResponse:
    state: BroadcastState = request.app["leaderarm_state"]
    socket = web.WebSocketResponse(heartbeat=20)
    await socket.prepare(request)
    queue = state.subscribe()
    disconnect = asyncio.create_task(socket.receive())
    try:
        if state.latest_json is not None:
            await socket.send_str(state.latest_json)
        while not socket.closed:
            next_sample = asyncio.create_task(queue.get())
            done, _ = await asyncio.wait(
                {next_sample, disconnect}, return_when=asyncio.FIRST_COMPLETED
            )
            if disconnect in done:
                next_sample.cancel()
                break
            encoded = next_sample.result()
            await socket.send_str(encoded)
            if socket.exception() is not None:
                break
    except (ConnectionError, asyncio.CancelledError):
        pass
    finally:
        disconnect.cancel()
        state.unsubscribe(queue)
        await socket.close()
    return socket


async def smoothing_handler(request: web.Request) -> web.Response:
    """Read the smoothing settings, or change them mid-stream with a POST."""
    control: SmoothingControl = request.app["leaderarm_smoothing"]
    if request.method == "POST":
        try:
            # json.JSONDecodeError is a ValueError, so this covers bad syntax.
            control.update(validated_smoothing_changes(await request.json()))
        except ValueError as exc:
            return web.json_response(
                {"error": str(exc), "smoothing": control.settings()},
                status=400,
                headers=cors_headers(),
            )
    return web.json_response(control.settings(), headers=cors_headers())


async def preflight_handler(_request: web.Request) -> web.Response:
    return web.Response(status=204, headers=cors_headers())


async def preview_handler(_request: web.Request) -> web.Response:
    return web.Response(text=PREVIEW_HTML, content_type="text/html")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Local Leader Arm streaming API")
    parser.add_argument("--host", default="127.0.0.1", help="listen address")
    parser.add_argument("--port", type=int, default=8765, help="listen port")
    parser.add_argument("--preview", action="store_true", help="open browser preview")
    parser.add_argument("--path", help="exact HID path from preview.py --list")
    parser.add_argument("--calibration", type=Path, default=DEFAULT_CALIBRATION_PATH)
    parser.add_argument("--zeros", help="temporary comma-separated zero offsets")
    parser.add_argument("--invert", default="1,1,1,1,1")
    parser.add_argument(
        "--invert-diff-1",
        "--invert-diff1",
        dest="invert_diff_1",
        action="store_true",
        help="invert the diff_1 sensor sign",
    )
    parser.add_argument(
        "--invert-diff-2",
        "--invert-diff2",
        dest="invert_diff_2",
        action="store_true",
        help="invert the diff_2 sensor sign",
    )
    parser.add_argument(
        "--invert-encoder",
        action="store_true",
        help="invert the auxiliary encoder position and delta",
    )
    parser.add_argument("--lengths", default="160,140,90")
    parser.add_argument(
        "--smoothing",
        action="store_true",
        help="start with teleop smoothing on (default: off, toggle at /api/smoothing)",
    )
    parser.add_argument(
        "--min-cutoff",
        type=float,
        default=TELEOP_MIN_CUTOFF_HZ,
        help="smoothing cutoff in Hz while a joint is still; lower is calmer",
    )
    parser.add_argument(
        "--beta",
        type=float,
        default=TELEOP_BETA,
        help="how fast the cutoff opens with joint speed; higher is more responsive",
    )
    return parser


async def run_server(args: argparse.Namespace) -> None:
    calibration_path = args.calibration.expanduser().resolve()
    if args.zeros is not None:
        zeros = parse_floats(args.zeros, len(JOINT_NAMES), "--zeros")
    else:
        zeros = load_zero_calibration(calibration_path) or (0.0,) * len(JOINT_NAMES)
    signs = list(parse_floats(args.invert, len(JOINT_NAMES), "--invert"))
    if args.invert_diff_1:
        signs[3] *= -1.0
    if args.invert_diff_2:
        signs[4] *= -1.0
    encoder_sign = -1 if args.invert_encoder else 1
    lengths = parse_floats(args.lengths, 3, "--lengths")
    if any(sign not in (-1.0, 1.0) for sign in signs):
        raise ValueError("--invert values must be 1 or -1")
    if any(length <= 0 for length in lengths):
        raise ValueError("--lengths values must be positive")

    if args.min_cutoff <= 0:
        raise ValueError("--min-cutoff must be positive")
    if args.beta < 0:
        raise ValueError("--beta must not be negative")
    smoothing = SmoothingControl(args.smoothing, args.min_cutoff, args.beta)

    state = BroadcastState()
    app = web.Application()
    app["leaderarm_state"] = state
    app["leaderarm_smoothing"] = smoothing
    app.router.add_get("/api/latest", latest_handler)
    app.router.add_get("/api/health", health_handler)
    app.router.add_get("/api/stream", stream_handler)
    app.router.add_get("/api/smoothing", smoothing_handler)
    app.router.add_post("/api/smoothing", smoothing_handler)
    app.router.add_options("/api/smoothing", preflight_handler)
    app.router.add_get("/preview", preview_handler)

    runner = web.AppRunner(app, access_log=None)
    await runner.setup()
    site = web.TCPSite(runner, args.host, args.port)
    await site.start()
    sensor_task = asyncio.create_task(
        sensor_loop(
            state, args.path, zeros, signs, lengths, smoothing, encoder_sign
        ),
        name="leaderarm-hid",
    )

    display_host = "127.0.0.1" if args.host in ("0.0.0.0", "::") else args.host
    base_url = f"http://{display_host}:{args.port}"
    print(f"Latest snapshot: {base_url}/api/latest")
    print(f"WebSocket stream: ws://{display_host}:{args.port}/api/stream")
    print(f"Preview: {base_url}/preview")
    if args.preview:
        await asyncio.to_thread(webbrowser.open, f"{base_url}/preview")

    stop = asyncio.Event()
    loop = asyncio.get_running_loop()
    for signal_name in (signal.SIGINT, signal.SIGTERM):
        try:
            loop.add_signal_handler(signal_name, stop.set)
        except NotImplementedError:
            pass
    try:
        await stop.wait()
    finally:
        sensor_task.cancel()
        await asyncio.gather(sensor_task, return_exceptions=True)
        await runner.cleanup()


def main() -> int:
    args = build_parser().parse_args()
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s %(levelname)s %(message)s",
    )
    try:
        asyncio.run(run_server(args))
    except (ValueError, OSError) as exc:
        print(f"error: {exc}")
        return 2
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
