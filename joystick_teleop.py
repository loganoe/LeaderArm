#!/usr/bin/env python3
# ROS 2 Jazzy's rclpy binaries on this machine target CPython 3.12.
# /// script
# requires-python = ">=3.12,<3.13"
# dependencies = [
#   "aiohttp>=3.11",
#   "numpy>=1.26",
#   "PyYAML>=6.0",
# ]
# ///
"""Drive the rover with only the joystick reported by ``server.py``.

Start the input server in one terminal, then run this file in another:

    uv run server.py
    source /opt/ros/jazzy/setup.bash
    uv run joystick_teleop.py

Only ``sample["joystick"]`` is used.  The five arm joint values, encoder, and
all other fields from the server are deliberately ignored.  If the WebSocket
disconnects, the joystick becomes invalid, or no fresh sample arrives within
the timeout, this node publishes zero velocity.

Default mapping:

    stick left/right ->  forward/reverse (``joystick.x``)
    stick up/down  ->  turn left/right (``-joystick.y``)

Diagonal stick positions are normalized to a unit circle, preventing both
linear and angular commands from reaching their individual maximums together.

The optional ``--deadman`` mode requires holding the joystick's push switch
while driving.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import math
import time
from dataclasses import dataclass
from urllib.parse import urlsplit, urlunsplit

from aiohttp import ClientError, ClientSession, ClientTimeout, WSMsgType
import rclpy
from geometry_msgs.msg import Twist


@dataclass(frozen=True)
class DriveCommand:
    linear_x: float = 0.0
    angular_z: float = 0.0


STOP = DriveCommand()


def websocket_endpoint(server_url: str) -> str:
    """Turn a server base URL into its joystick stream URL."""
    parts = urlsplit(server_url)
    scheme = {"http": "ws", "https": "wss"}.get(parts.scheme, parts.scheme)
    if scheme not in ("ws", "wss") or not parts.netloc:
        raise ValueError("--server must be an http:// or https:// URL")
    return urlunsplit((scheme, parts.netloc, "/api/stream", "", ""))


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


def apply_deadzone(value: float, deadzone: float) -> float:
    """Remove stick center noise and rescale the remaining range to 0..1."""
    magnitude = abs(value)
    if magnitude <= deadzone:
        return 0.0
    magnitude = (magnitude - deadzone) / (1.0 - deadzone)
    return math.copysign(clamp(magnitude, 0.0, 1.0), value)


def normalize_stick(x: float, y: float) -> tuple[float, float]:
    """Keep the two-axis stick command inside a unit circle."""
    magnitude = math.hypot(x, y)
    if magnitude > 1.0:
        return x / magnitude, y / magnitude
    return x, y


def number(value: object) -> float | None:
    # bool is an int subclass, but it is not a valid axis value.
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    value = float(value)
    return value if math.isfinite(value) else None


def command_from_payload(
    payload: object, args: argparse.Namespace
) -> DriveCommand | None:
    """Extract a safe drive command, or None when the joystick is unusable."""
    if not isinstance(payload, dict):
        return None
    joystick = payload.get("joystick")
    if not isinstance(joystick, dict) or joystick.get("valid") is not True:
        return None

    normalized = joystick.get("normalized")
    if not isinstance(normalized, dict):
        return None
    x = number(normalized.get("x"))
    y = number(normalized.get("y"))
    if x is None or y is None:
        return None

    x = clamp(x, -1.0, 1.0)
    y = clamp(y, -1.0, 1.0)
    if args.invert_x:
        x = -x
    if args.invert_y:
        y = -y
    x = apply_deadzone(x, args.deadzone)
    y = apply_deadzone(y, args.deadzone)
    x, y = normalize_stick(x, y)

    if args.deadman and joystick.get("pressed") is not True:
        return STOP

    return DriveCommand(
        linear_x=clamp(x * args.linear_speed, -args.linear_speed, args.linear_speed),
        angular_z=clamp(-y * args.angular_speed, -args.angular_speed, args.angular_speed),
    )


def publish_command(publisher: object, command: DriveCommand) -> None:
    message = Twist()
    message.linear.x = command.linear_x
    message.angular.z = command.angular_z
    publisher.publish(message)  # type: ignore[attr-defined]


def report_status(status: str, previous: str | None) -> str:
    if status != previous:
        print(status, flush=True)
    return status


async def publish_during_reconnect(
    publisher: object,
    node: object,
    delay_s: float,
    publish_period_s: float,
) -> None:
    """Keep publishing stop commands while waiting to reconnect."""
    end = time.monotonic() + delay_s
    while rclpy.ok() and time.monotonic() < end:
        publish_command(publisher, STOP)
        rclpy.spin_once(node, timeout_sec=0.0)  # type: ignore[arg-type]
        await asyncio.sleep(min(publish_period_s, max(0.0, end - time.monotonic())))


async def run_stream(
    socket: object,
    publisher: object,
    node: object,
    args: argparse.Namespace,
) -> None:
    """Consume one WebSocket connection and publish at a fixed ROS rate."""
    publish_period_s = 1.0 / args.publish_rate
    next_publish = time.monotonic()
    command = STOP
    last_valid_sample = 0.0
    status: str | None = None
    receive_task = asyncio.create_task(socket.receive())  # type: ignore[attr-defined]

    try:
        while rclpy.ok() and not socket.closed:  # type: ignore[attr-defined]
            now = time.monotonic()
            wait_s = max(0.0, next_publish - now)
            done, _ = await asyncio.wait({receive_task}, timeout=wait_s)

            if receive_task in done:
                message = receive_task.result()
                if message.type == WSMsgType.TEXT:
                    try:
                        payload = json.loads(message.data)
                        new_command = command_from_payload(payload, args)
                    except (TypeError, ValueError, json.JSONDecodeError):
                        new_command = None

                    received_at = time.monotonic()
                    if new_command is None:
                        command = STOP
                        last_valid_sample = 0.0
                        status = report_status(
                            "waiting for a valid joystick sample", status
                        )
                    else:
                        command = new_command
                        last_valid_sample = received_at
                        status = report_status("joystick live", status)
                elif message.type in (WSMsgType.CLOSE, WSMsgType.CLOSED):
                    raise ConnectionError("joystick stream closed")
                elif message.type == WSMsgType.ERROR:
                    raise ConnectionError(f"joystick stream error: {socket.exception()}")  # type: ignore[attr-defined]

                if not socket.closed:  # type: ignore[attr-defined]
                    receive_task = asyncio.create_task(
                        socket.receive()  # type: ignore[attr-defined]
                    )

            now = time.monotonic()
            if last_valid_sample and now - last_valid_sample > args.input_timeout:
                command = STOP
                last_valid_sample = 0.0
                status = report_status("joystick input stale; robot stopped", status)

            if now >= next_publish:
                publish_command(publisher, command)
                rclpy.spin_once(node, timeout_sec=0.0)  # type: ignore[arg-type]
                # If the event loop was delayed, do not publish a burst of old
                # commands; resume from one period after the current time.
                next_publish = now + publish_period_s
    finally:
        if not receive_task.done():
            receive_task.cancel()
        await asyncio.gather(receive_task, return_exceptions=True)
        if rclpy.ok():
            publish_command(publisher, STOP)


async def run(args: argparse.Namespace) -> None:
    stream_url = websocket_endpoint(args.server)
    rclpy.init(args=[])
    node = rclpy.create_node("joystick_teleop")
    publisher = node.create_publisher(Twist, args.topic, 10)
    timeout = ClientTimeout(total=None, sock_connect=2.0)
    status: str | None = None

    print(f"joystick teleop publishing {args.topic}", flush=True)
    print(f"reading joystick stream from {stream_url}", flush=True)
    print(
        f"max linear={args.linear_speed:.2f} m/s  "
        f"max angular={args.angular_speed:.2f} rad/s  "
        f"deadzone={args.deadzone:.2f}  deadman={'on' if args.deadman else 'off'}",
        flush=True,
    )

    try:
        async with ClientSession(timeout=timeout) as session:
            while rclpy.ok():
                try:
                    status = report_status("connecting to joystick stream", status)
                    async with session.ws_connect(
                        stream_url, heartbeat=20, timeout=2.0
                    ) as socket:
                        status = report_status("joystick stream connected", status)
                        await run_stream(socket, publisher, node, args)
                except asyncio.CancelledError:
                    raise
                except (ClientError, asyncio.TimeoutError, OSError, ConnectionError) as exc:
                    status = report_status(f"stream unavailable; robot stopped ({exc})", status)
                    await publish_during_reconnect(
                        publisher, node, args.reconnect_delay, 1.0 / args.publish_rate
                    )
    finally:
        if rclpy.ok():
            # Send more than one stop on exit so a single lost UDP/ROS sample
            # cannot leave the drivebase moving until its own watchdog expires.
            for _ in range(3):
                publish_command(publisher, STOP)
            node.destroy_node()
            rclpy.shutdown()
        print("teleop stopped, robot halted.", flush=True)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--server",
        default="http://127.0.0.1:8765",
        help="server.py base URL (default: http://127.0.0.1:8765)",
    )
    parser.add_argument(
        "--topic", default="/cmd_vel", help="ROS Twist topic (default: /cmd_vel)"
    )
    parser.add_argument(
        "--linear-speed",
        type=float,
        default=0.2,
        help="maximum forward/reverse speed in m/s (default: 0.4)",
    )
    parser.add_argument(
        "--angular-speed",
        type=float,
        default=1.0,
        help="maximum turn speed in rad/s (default: 2.0)",
    )
    parser.add_argument(
        "--deadzone",
        type=float,
        default=0.20,
        help="center deadzone from 0 to 1 (default: 0.20)",
    )
    parser.add_argument(
        "--input-timeout",
        type=float,
        default=0.20,
        help="stop after this many seconds without a valid sample (default: 0.20)",
    )
    parser.add_argument(
        "--publish-rate",
        type=float,
        default=50.0,
        help="ROS command publish rate in Hz (default: 50)",
    )
    parser.add_argument(
        "--reconnect-delay",
        type=float,
        default=0.50,
        help="seconds between WebSocket reconnect attempts (default: 0.50)",
    )
    parser.add_argument(
        "--invert-x", action="store_true", help="reverse forward/reverse drive direction"
    )
    parser.add_argument(
        "--invert-y", action="store_true", help="reverse turn direction"
    )
    parser.add_argument(
        "--deadman",
        action="store_true",
        help="require holding the joystick push switch to drive",
    )
    return parser


def validate_args(args: argparse.Namespace) -> None:
    if not 0.0 <= args.deadzone < 1.0:
        raise ValueError("--deadzone must be at least 0 and less than 1")
    if args.linear_speed <= 0.0 or not math.isfinite(args.linear_speed):
        raise ValueError("--linear-speed must be finite and greater than 0")
    if args.angular_speed <= 0.0 or not math.isfinite(args.angular_speed):
        raise ValueError("--angular-speed must be finite and greater than 0")
    if args.input_timeout <= 0.0 or not math.isfinite(args.input_timeout):
        raise ValueError("--input-timeout must be finite and greater than 0")
    if args.publish_rate <= 0.0 or not math.isfinite(args.publish_rate):
        raise ValueError("--publish-rate must be finite and greater than 0")
    if args.reconnect_delay < 0.0 or not math.isfinite(args.reconnect_delay):
        raise ValueError("--reconnect-delay must be finite and non-negative")


def main() -> int:
    args = build_parser().parse_args()
    try:
        validate_args(args)
        asyncio.run(run(args))
    except (ValueError, RuntimeError) as exc:
        print(f"error: {exc}")
        return 2
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
