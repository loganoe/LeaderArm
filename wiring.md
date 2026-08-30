# Leader Arm Wiring

This layout reads five AS5600 magnetic encoders over one TCA9548A I2C
multiplexer. Each AS5600 has the fixed address `0x36`, so each encoder uses a
separate TCA9548A channel. No arm joint uses an analog input, and there is no
wrist-roll potentiometer.

## ESP32-S3 Pin Map

| Function | ESP32-S3 connection | Destination |
|---|---:|---|
| I2C data | GPIO 8 | TCA9548A `SDA` |
| I2C clock | GPIO 9 | TCA9548A `SCL` |
| Auxiliary encoder clock | GPIO 13 | Encoder `CLK` |
| Auxiliary encoder direction | GPIO 15 | Encoder `DT` |
| Auxiliary encoder switch | GPIO 16 | Encoder `SW` |
| Joystick X | GPIO 5 | Joystick `VRx` |
| Joystick Y | GPIO 6 | Joystick `VRy` |
| Joystick switch | GPIO 7 | Joystick `SW` |

GPIO 4, GPIO 10, GPIO 11, GPIO 12, and GPIO 17 are no longer used by this
wiring. Remove the old wrist-roll potentiometer and its wiper connection.

## TCA9548A Connections

The firmware expects the TCA9548A at address `0x70`:

| TCA9548A pin | Connection |
|---|---|
| `VIN` / `VCC` | ESP32-S3 `3V3` |
| `GND` | ESP32-S3 `GND` |
| `SDA` | ESP32-S3 GPIO 8 |
| `SCL` | ESP32-S3 GPIO 9 |
| `A0`, `A1`, `A2` | `GND` (selects address `0x70`) |
| `RST` / `RESET` | `3V3` (many breakout boards already pull this high) |

Do not power the multiplexer from `5V`. Keeping it at `3V3` ensures the I2C
signals presented to the ESP32-S3 remain within its logic limits.

## Five AS5600 Connections

Connect one AS5600 to each downstream channel in this exact order. TCA9548A
breakouts commonly label the channel pins `SD0`/`SC0` through `SD7`/`SC7`.

| TCA channel | Joint | AS5600 `SDA` | AS5600 `SCL` |
|---:|---|---|---|
| 0 | Base | `SD0` | `SC0` |
| 1 | Shoulder | `SD1` | `SC1` |
| 2 | Elbow | `SD2` | `SC2` |
| 3 | Diff 1 | `SD3` | `SC3` |
| 4 | Diff 2 | `SD4` | `SC4` |

TCA9548A channels 5, 6, and 7 are unused.

For every AS5600 board, make the remaining connections as follows:

| AS5600 pin | Connection |
|---|---|
| `VCC` / `VDD` | ESP32-S3 `3V3` |
| `GND` | ESP32-S3 `GND` |
| `SDA` | Matching TCA9548A `SDn` pin from the table above |
| `SCL` | Matching TCA9548A `SCn` pin from the table above |
| `DIR` | `GND` for clockwise-increasing values, or `3V3` to reverse direction |
| `OUT` | Not connected |

All grounds must be connected together. Power every AS5600 board from `3V3`,
not `5V`.

### I2C Pull-ups

The upstream GPIO 8/GPIO 9 bus needs one pull-up pair:

- One **4.7 kOhm** resistor from SDA to `3V3`.
- One **4.7 kOhm** resistor from SCL to `3V3`.

Many TCA9548A breakout boards already include this upstream pair. Each enabled
downstream channel also needs its own pull-up pair. Most AS5600 breakout boards
include their own SDA/SCL pull-ups, which is sufficient because this design has
only one encoder per channel. If you use bare AS5600 ICs or boards without
pull-ups, add one 4.7 kOhm pair on each channel. Do not add a duplicate pair
where pull-ups are already fitted.

Keep SDA/SCL wires short and route a ground wire alongside them. The firmware
runs the bus at 100 kHz for better tolerance of wiring through the arm.

## Joystick

Connect the joystick module as follows:

| Joystick pin | ESP32-S3 connection |
|---|---|
| `GND` | `GND` |
| `VRx` | GPIO 5 |
| `VRy` | GPIO 6 |
| `SW` | GPIO 7 |

If the module has a `VCC` or `+` pin, connect it to the ESP32-S3 `3V3` pin.
Do not power the joystick from `5V`: both analog outputs must stay between 0 V
and 3.3 V. The firmware samples `VRx` and `VRy` as 12-bit values from 0 to
4095. The switch uses the ESP32-S3 internal pull-up and is active-low, so it
reads as pressed when `SW` is connected to GND.

## Auxiliary Rotary Encoder and Push Switch

This input is not an arm axis. It is included in every HID report for menus,
mode selection, or other teleoperator controls.

| Rotary encoder pin | ESP32-S3 connection |
|---|---|
| `CLK` | GPIO 13 |
| `DT` | GPIO 15 |
| `SW` | GPIO 16 |
| `+` | `3V3` |
| `GND` | `GND` |

The firmware enables internal pull-ups and treats `SW` as active-low. Encoder
position is reported as signed quadrature-transition counts; a typical encoder
produces four counts per physical detent. If rotation is reversed, swap `CLK`
and `DT`. The report also contains the live pressed state and a cumulative
16-bit click counter so short presses are not lost.

## USB Connection

Connect the computer to the ESP32-S3's **native USB/OTG port**. Some development
boards have a second connector backed by a USB-to-UART chip; that connector
cannot expose the HID interface from this firmware.

Use these Arduino IDE settings:

- Board: `ESP32S3 Dev Module`, or the exact entry for your board
- USB Mode: `USB-OTG (TinyUSB)`
- USB CDC On Boot: `Disabled`

GPIO availability varies between ESP32-S3 development boards. If a listed pin
is used by built-in flash, PSRAM, a display, or another onboard peripheral on
your exact board, change the matching pin constant near the top of
`firmware.ino` before wiring it.

## Straight-Up Zero Calibration

Protocol v4 uses the new five-sensor layout, so calibration files from the old
six-axis layout are ignored. Recalibrate once after this change. Start the
server without offsets, hold the arm in its straight-up reference pose, and
read the five values under `degrees` from `/api/latest`. Restart the server with
those values passed to `--zeros`.

Five-value `server.py --zeros` and `--invert` arguments use this order: base,
shoulder, elbow, diff 1, diff 2. For example:

```bash
uv run server.py --zeros 10.0,20.0,30.0,40.0,50.0
```

Use `--calibration PATH` if you maintain a calibration JSON file containing
matching `zero_degrees` entries for `base`, `shoulder`, `elbow`, `diff_1`, and
`diff_2`.

## Local Streaming API

Run `uv run server.py` to expose the current arm and auxiliary-input data at:

- `http://127.0.0.1:8765/api/latest` for the latest JSON snapshot.
- `ws://127.0.0.1:8765/api/stream` for continuous low-latency reports.
- `http://127.0.0.1:8765/api/health` for connection status.

Each sample includes a `joystick` object. `joystick.raw.x` and `.y` are the
12-bit ADC readings, `joystick.normalized.x` and `.y` map them to approximately
`-1.0..1.0`, and `joystick.pressed` is the active-low `SW` state. Check
`joystick.valid` before using those values; it is false when the running
firmware does not expose the joystick feature report.

The `raw`, `degrees`, and `valid` objects contain all five sensor names: `base`,
`shoulder`, `elbow`, `diff_1`, and `diff_2`. The auxiliary encoder remains in
the separate `encoder` object.

Run `uv run server.py --preview` to start the same API and open its browser
preview. Each WebSocket client has a one-report queue; if it falls behind, the
server drops stale pending data rather than adding latency.
