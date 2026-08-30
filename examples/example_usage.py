#!/usr/bin/env python3
# /// script
# requires-python = ">=3.10"
# dependencies = [
#   "aiohttp>=3.11",
# ]
# ///
"""Small client example for the Leader Arm local HTTP/WebSocket API.

Run the server first with ``uv run server.py``. This example fetches one
snapshot, then listens to the low-latency stream and prints a compact summary.
"""

from __future__ import annotations

import argparse
import asyncio
import json
from urllib.parse import urlsplit, urlunsplit

from aiohttp import ClientSession, ClientTimeout, WSMsgType


def endpoint(server_url: str, path: str) -> str:
    """Build an API endpoint while preserving a custom host and port."""
    return f"{server_url.rstrip('/')}{path}"


def websocket_endpoint(server_url: str) -> str:
    parts = urlsplit(server_url)
    scheme = {"http": "ws", "https": "wss"}.get(parts.scheme, parts.scheme)
    return urlunsplit((scheme, parts.netloc, "/api/stream", "", ""))


def print_sample(payload: dict, *, prefix: str = "sample") -> None:
    """Print the values a teleoperator would commonly consume."""
    degrees = payload.get("degrees", {})
    encoder = payload.get("encoder", {})
    print(
        f"{prefix} seq={payload.get('sequence', '?'):>6} "
        f"base={degrees.get('base', 0.0):7.2f}° "
        f"shoulder={degrees.get('shoulder', 0.0):7.2f}° "
        f"elbow={degrees.get('elbow', 0.0):7.2f}° "
        f"wrist_pitch={degrees.get('wrist_pitch', 0.0):7.2f}° "
        f"encoder={encoder.get('position', 0):+6d} "
        f"delta={encoder.get('delta', 0):+4d} "
        f"switch={'DOWN' if encoder.get('pressed', False) else 'up'} "
        f"clicks={encoder.get('click_count', 0)} "
        f"new_clicks={encoder.get('clicks', 0)}"
    )


async def get_json(session: ClientSession, url: str) -> dict:
    async with session.get(url) as response:
        response.raise_for_status()
        return await response.json()


async def run(args: argparse.Namespace) -> None:
    server_url = args.server.rstrip("/")
    timeout = ClientTimeout(total=5)

    async with ClientSession(timeout=timeout) as session:
        health = await get_json(session, endpoint(server_url, "/api/health"))
        print("health:", json.dumps(health, separators=(",", ":")))

        latest = await get_json(session, endpoint(server_url, "/api/latest"))
        if args.raw:
            print(json.dumps(latest, indent=2))
        else:
            print_sample(latest, prefix="latest")
        if args.latest:
            return

        print(
            f"streaming from {websocket_endpoint(server_url)} "
            f"(count={args.count or 'until Ctrl-C'})"
        )
        received = 0
        async with session.ws_connect(
            websocket_endpoint(server_url), heartbeat=20
        ) as socket:
            while args.count == 0 or received < args.count:
                message = await socket.receive(timeout=args.timeout)
                if message.type == WSMsgType.TEXT:
                    payload = json.loads(message.data)
                    if args.raw:
                        print(json.dumps(payload, separators=(",", ":")))
                    else:
                        print_sample(payload)
                    received += 1
                elif message.type in (WSMsgType.CLOSE, WSMsgType.CLOSED):
                    raise RuntimeError("server closed the WebSocket")
                elif message.type == WSMsgType.ERROR:
                    raise RuntimeError(f"WebSocket error: {socket.exception()}")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--server",
        default="http://127.0.0.1:8765",
        help="server base URL (default: http://127.0.0.1:8765)",
    )
    parser.add_argument(
        "--count",
        type=int,
        default=20,
        help="stream reports to print; use 0 for continuous mode (default: 20)",
    )
    parser.add_argument(
        "--latest",
        action="store_true",
        help="fetch /api/latest and exit without opening the WebSocket",
    )
    parser.add_argument(
        "--raw",
        action="store_true",
        help="print complete JSON payloads instead of compact summaries",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=5.0,
        help="seconds to wait for each WebSocket report (default: 5)",
    )
    return parser


if __name__ == "__main__":
    try:
        asyncio.run(run(build_parser().parse_args()))
    except KeyboardInterrupt:
        print("\nstopped")
