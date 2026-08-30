# Leader Arm API example

`server.py` reads the ESP32 HID device and makes the newest processed sample
available to local programs. Start it from the project directory:

```bash
uv run server.py
```

Add `--preview` to open the browser visualization at the same time:

```bash
uv run server.py --preview
```

The server listens on `127.0.0.1:8765` by default. Keep one server running,
then run the example client in a second terminal:

```bash
uv run examples/example_usage.py --count 20
```

The example fetches health and one snapshot over HTTP, then prints 20 live
reports from the WebSocket. Use `--count 0` for continuous output, `--latest`
to only make the HTTP snapshot request, or `--raw` to print complete JSON:

```bash
uv run examples/example_usage.py --count 0
uv run examples/example_usage.py --latest --raw
```

## Endpoints

| Endpoint | Use |
|---|---|
| `GET /api/health` | Connection status, latest-sample status, and client count |
| `GET /api/latest` | The newest JSON sample; useful for polling or a one-shot read |
| `WS /api/stream` | Continuous reports at approximately 100 Hz |

For a different port or host, pass the same base URL to the example:

```bash
uv run server.py --host 127.0.0.1 --port 9000
uv run examples/example_usage.py --server http://127.0.0.1:9000
```

## Sample payload

Each HTTP/WebSocket sample has this shape (values abbreviated):

```json
{
  "type": "leaderarm.sample.v2",
  "sequence": 1234,
  "device_ms": 45678,
  "status": 31,
  "valid": {"base": true, "shoulder": true, "elbow": true,
             "wrist_pitch": true, "wrist_roll": true},
  "raw": {"base": 1000, "shoulder": 2000, "elbow": 1500,
          "wrist_pitch": 1800, "wrist_roll": 2048},
  "degrees": {"base": 12.3, "shoulder": 45.6, "elbow": 22.0,
              "wrist_pitch": -5.0, "wrist_roll": 3.1},
  "points": [[0, 0, 0], [0, 0, 160], [10, 0, 280], [20, 0, 370]],
  "encoder": {
    "position": 16,
    "delta": 4,
    "pressed": false,
    "click_count": 3,
    "clicks": 0
  },
  "joystick": {
    "valid": true,
    "raw": {"x": 2048, "y": 2040},
    "normalized": {"x": 0.0002, "y": -0.0037},
    "pressed": false
  }
}
```

`sequence` increments for each device report. `encoder.position` is the
signed quadrature-transition count; `encoder.delta` is the change since the
previous report delivered to that server. `click_count` is a cumulative
16-bit counter, while `clicks` reports newly detected clicks since the prior
report. The `pressed` flag is the current state of the encoder push switch.

`joystick.raw.x` and `.y` are 12-bit VRx/VRy readings from 0 to 4095.
`joystick.normalized.x` and `.y` map those readings to approximately -1.0..1.0,
and `joystick.pressed` is the active-low SW state. Check `joystick.valid` before
using them; it is false when the firmware does not expose the joystick feature
report.

The WebSocket keeps only one pending report per client. If a consumer falls
behind, stale pending data is discarded so its latency stays bounded. A client
should therefore process each message promptly and use `sequence` to detect
missed reports if that matters to its application.

The server owns the HID connection; do not run `preview.py` and `server.py` at
the same time. The example client does not access USB and can run alongside
the server or any number of other API clients.
