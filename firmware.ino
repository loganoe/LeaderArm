/*
  Leader arm sensor interface for ESP32-S3.

  Hardware:
    TCA9548A upstream I2C: GPIO 8 SDA, GPIO 9 SCL (hardware I2C Wire)
    Base AS5600:           TCA9548A channel 0
    Shoulder AS5600:       TCA9548A channel 1
    Elbow AS5600:          TCA9548A channel 2
    Differential 1 AS5600: TCA9548A channel 3
    Differential 2 AS5600: TCA9548A channel 4
    Auxiliary encoder:   GPIO 13 CLK, GPIO 15 DT, GPIO 16 SW
    Joystick:            GPIO 5 VRx, GPIO 6 VRy, GPIO 7 SW

  Power every sensor and the multiplexer from 3.3 V and share ground. The
  TCA9548A gives each fixed-address (0x36) AS5600 its own downstream I2C
  channel. No arm joint uses an analog input. See wiring.md for the complete
  connections.

  Arduino IDE settings (Arduino-ESP32 3.x):
    Board:            ESP32S3 Dev Module (or your exact S3 board)
    USB Mode:         USB-OTG (TinyUSB)
    USB CDC On Boot:  Disabled

  Plug the computer into the ESP32-S3 native USB/OTG connector, not a separate
  USB-to-UART connector. The sketch enumerates as a vendor-defined HID device.
*/

#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

#ifndef ARDUINO_USB_MODE
#error "This target does not provide an Arduino native USB interface"
#elif ARDUINO_USB_MODE == 1
#error "Select Tools > USB Mode > USB-OTG (TinyUSB), not Hardware CDC/JTAG"
#endif

#include "USB.h"
#include "USBHIDVendor.h"

namespace {

constexpr uint8_t I2C_SDA_PIN = 8;
constexpr uint8_t I2C_SCL_PIN = 9;
constexpr uint8_t ENCODER_CLK_PIN = 13;
constexpr uint8_t ENCODER_DT_PIN = 15;
constexpr uint8_t ENCODER_SW_PIN = 16;
constexpr uint8_t JOYSTICK_X_PIN = 5;
constexpr uint8_t JOYSTICK_Y_PIN = 6;
constexpr uint8_t JOYSTICK_SW_PIN = 7;
constexpr uint8_t ANALOG_SAMPLE_COUNT = 4;
constexpr uint32_t ENCODER_BUTTON_DEBOUNCE_MS = 20;
constexpr uint32_t JOYSTICK_BUTTON_DEBOUNCE_MS = 20;

constexpr uint8_t TCA9548A_ADDRESS = 0x70;  // A0/A1/A2 tied to GND.
constexpr uint8_t AS5600_COUNT = 5;
constexpr uint8_t AS5600_ADDRESS = 0x36;
constexpr uint8_t AS5600_RAW_ANGLE_HIGH = 0x0C;
constexpr uint8_t AS5600_STATUS = 0x0B;
constexpr uint8_t AS5600_MAGNET_DETECTED = 1U << 5;

constexpr uint16_t REPORT_MAGIC = 0x4C41;  // Bytes on the wire: "AL".
constexpr uint8_t PROTOCOL_VERSION = 4;
constexpr uint8_t REPORT_SIZE = 34;
constexpr uint32_t REPORT_INTERVAL_US = 10000;  // 100 Hz.
constexpr uint16_t JOYSTICK_FEATURE_MAGIC = 0x4A53;  // Bytes on the wire: "SJ".
constexpr uint8_t JOYSTICK_FEATURE_VERSION = 1;
constexpr uint8_t JOYSTICK_FEATURE_REPORT_ID = 8;
constexpr uint8_t JOYSTICK_FEATURE_SIZE = 10;
constexpr uint8_t DRIVE_CONFIG_REPORT_ID = 9;
constexpr uint8_t DRIVE_CONFIG_SIZE = 16;
constexpr uint8_t SENSOR_DIAGNOSTICS_VERSION = 1;
constexpr uint8_t ESPNOW_CHANNEL = 1;
constexpr uint32_t ESPNOW_MAGIC = 0x44554D45UL;  // "DUME"
constexpr uint8_t ESPNOW_VERSION = 1;
constexpr uint8_t DRIVE_FLAG_ENABLED = 1U << 0;
constexpr uint8_t DRIVE_FLAG_DEADMAN = 1U << 1;
constexpr uint8_t DRIVE_FLAG_INVERT_X = 1U << 2;
constexpr uint8_t DRIVE_FLAG_INVERT_Y = 1U << 3;
constexpr uint16_t DRIVE_CONFIG_MAGIC = 0x4344;  // Bytes on wire: "DC".
constexpr uint8_t DRIVE_CONFIG_VERSION = 1;

enum class AS5600ReadResult : uint8_t {
  OK = 0,
  TCA_SELECT_FAILED = 1,
  STATUS_READ_FAILED = 2,
  MAGNET_NOT_DETECTED = 3,
  ANGLE_READ_FAILED = 4,
};

// USBHIDVendor sends fixed-size reports. Protocol v4 remains exactly 34 bytes.
struct __attribute__((packed)) ArmReport {
  uint16_t magic;
  uint8_t version;
  uint8_t status;  // Bits 0..4: a fresh sample is available for each sensor.
  uint32_t sequence;
  uint32_t timestampMs;
  // TCA channels 0..4: base, shoulder, elbow, differential 1, differential 2.
  uint16_t raw[AS5600_COUNT];
  int32_t encoderPosition;  // Signed quadrature-transition count.
  uint8_t encoderButtons;   // Bit 0: rotary encoder switch is held down.
  uint16_t encoderClickCount;  // Increments once per debounced press.
  uint16_t crc16;       // CRC over all bytes preceding crc16.
  // Post-CRC diagnostics: packed 3-bit sensor results plus a layout version.
  uint8_t reserved[3];
};

static_assert(sizeof(ArmReport) == REPORT_SIZE, "ArmReport must be 34 bytes");

// The joystick stays in a separate HID feature report so it can be polled
// independently of the arm and auxiliary-encoder input report.
struct __attribute__((packed)) JoystickFeatureReport {
  uint16_t magic;
  uint8_t version;
  uint16_t x;
  uint16_t y;
  uint8_t buttons;  // Bit 0: joystick SW is held down.
  uint16_t crc16;   // CRC over all bytes preceding crc16.
};

static_assert(sizeof(JoystickFeatureReport) == JOYSTICK_FEATURE_SIZE,
              "JoystickFeatureReport has an unexpected size");

// Host-writable HID feature report. Values are persisted in the leader arm's
// NVS, so teleop behavior follows the arm to whichever computer powers it.
struct __attribute__((packed)) DriveConfigReport {
  uint16_t magic;
  uint8_t version;
  uint8_t flags;
  uint16_t deadzonePermille;
  uint16_t linearMmS;
  uint16_t angularMradS;
  uint16_t centerX;
  uint16_t centerY;
  uint16_t crc16;
};

static_assert(sizeof(DriveConfigReport) == DRIVE_CONFIG_SIZE,
              "DriveConfigReport has an unexpected size");

struct __attribute__((packed)) DirectDrivePacket {
  uint32_t magic;
  uint8_t version;
  uint8_t flags;
  uint16_t sequence;
  int16_t linearMmS;
  int16_t angularMradS;
  uint16_t crc16;
};

static_assert(sizeof(DirectDrivePacket) == 14,
              "DirectDrivePacket wire layout changed");

volatile uint16_t joystickX = 0;
volatile uint16_t joystickY = 0;
volatile uint8_t joystickButtons = 0;
uint32_t nextReportUs = 0;
uint32_t sequenceNumber = 0;
uint16_t lastRaw[AS5600_COUNT] = {};
volatile int32_t encoderPosition = 0;
volatile uint8_t previousEncoderState = 0;
bool encoderButtonRaw = false;
bool encoderButtonPressed = false;
uint32_t encoderButtonChangedMs = 0;
uint16_t encoderClickCount = 0;
bool joystickButtonRaw = false;
bool joystickButtonPressed = false;
uint32_t joystickButtonChangedMs = 0;
DriveConfigReport driveConfig = {
    DRIVE_CONFIG_MAGIC, DRIVE_CONFIG_VERSION, DRIVE_FLAG_ENABLED,
    200,  // 20% deadzone.
    200,  // 0.2 m/s.
    1000, // 1.0 rad/s.
    2048, 2048, 0};
portMUX_TYPE driveConfigMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool driveConfigDirty = false;
bool espNowReady = false;
uint16_t driveSequence = 0;
const uint8_t ESPNOW_BROADCAST_ADDRESS[6] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

constexpr uint8_t JOYSTICK_FEATURE_DESCRIPTOR[] = {
    0x06, 0x00, 0xFF,                    // Usage Page: vendor-defined
    0x09, 0x01,                          // Usage
    0xA1, 0x01,                          // Application collection
    0x85, JOYSTICK_FEATURE_REPORT_ID,    // Report ID
    0x15, 0x00,                          // Logical minimum: 0
    0x26, 0xFF, 0x00,                    // Logical maximum: 255
    0x75, 0x08,                          // Report size: 8 bits
    0x95, JOYSTICK_FEATURE_SIZE,         // Report count: 10 bytes
    0xB1, 0x02,                          // Feature: data, variable, absolute
    0x85, DRIVE_CONFIG_REPORT_ID,        // Report ID
    0x95, DRIVE_CONFIG_SIZE,             // Report count: 16 bytes
    0xB1, 0x02,                          // Feature: data, variable, absolute
    0xC0                                 // End collection
};

// Index is previous AB in bits 3..2 and current AB in bits 1..0. Invalid
// two-bit jumps and contact bounce that reverses direction contribute zero or
// cancel naturally. Most mechanical encoders produce four counts per detent.
DRAM_ATTR const int8_t ENCODER_TRANSITIONS[16] = {
    0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

void ARDUINO_ISR_ATTR handleEncoderChange() {
  const uint8_t current =
      (digitalRead(ENCODER_CLK_PIN) << 1) | digitalRead(ENCODER_DT_PIN);
  const uint8_t transition = (previousEncoderState << 2) | current;
  encoderPosition += ENCODER_TRANSITIONS[transition];
  previousEncoderState = current;
}

void updateEncoderButton() {
  const bool rawPressed = digitalRead(ENCODER_SW_PIN) == LOW;
  const uint32_t now = millis();
  if (rawPressed != encoderButtonRaw) {
    encoderButtonRaw = rawPressed;
    encoderButtonChangedMs = now;
  }
  if (rawPressed != encoderButtonPressed &&
      static_cast<uint32_t>(now - encoderButtonChangedMs) >=
          ENCODER_BUTTON_DEBOUNCE_MS) {
    encoderButtonPressed = rawPressed;
    if (encoderButtonPressed) {
      ++encoderClickCount;
    }
  }
}

void updateJoystickButton() {
  const bool rawPressed = digitalRead(JOYSTICK_SW_PIN) == LOW;
  const uint32_t now = millis();
  if (rawPressed != joystickButtonRaw) {
    joystickButtonRaw = rawPressed;
    joystickButtonChangedMs = now;
  }
  if (rawPressed != joystickButtonPressed &&
      static_cast<uint32_t>(now - joystickButtonChangedMs) >=
          JOYSTICK_BUTTON_DEBOUNCE_MS) {
    joystickButtonPressed = rawPressed;
  }
  joystickButtons = joystickButtonPressed ? 0x01 : 0x00;
}

uint16_t crc16Ccitt(const uint8_t *data, size_t length) {
  uint16_t crc = 0xFFFF;
  while (length-- > 0) {
    crc ^= static_cast<uint16_t>(*data++) << 8;
    for (uint8_t bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                           : static_cast<uint16_t>(crc << 1);
    }
  }
  return crc;
}

bool validDriveConfig(const DriveConfigReport &config) {
  return config.magic == DRIVE_CONFIG_MAGIC &&
         config.version == DRIVE_CONFIG_VERSION &&
         config.deadzonePermille < 1000 && config.linearMmS > 0 &&
         config.linearMmS <= 2000 && config.angularMradS > 0 &&
         config.angularMradS <= 10000 && config.centerX > 0 &&
         config.centerX < 4095 && config.centerY > 0 &&
         config.centerY < 4095 &&
         config.crc16 == crc16Ccitt(
             reinterpret_cast<const uint8_t *>(&config),
             offsetof(DriveConfigReport, crc16));
}

DriveConfigReport snapshotDriveConfig() {
  portENTER_CRITICAL(&driveConfigMux);
  DriveConfigReport snapshot = driveConfig;
  portEXIT_CRITICAL(&driveConfigMux);
  snapshot.crc16 = crc16Ccitt(
      reinterpret_cast<const uint8_t *>(&snapshot),
      offsetof(DriveConfigReport, crc16));
  return snapshot;
}

void loadDriveConfig() {
  Preferences preferences;
  if (!preferences.begin("drive_teleop", true)) return;
  DriveConfigReport loaded = driveConfig;
  loaded.flags = preferences.getUChar("flags", loaded.flags);
  loaded.deadzonePermille = preferences.getUShort("deadzone", loaded.deadzonePermille);
  loaded.linearMmS = preferences.getUShort("linear", loaded.linearMmS);
  loaded.angularMradS = preferences.getUShort("angular", loaded.angularMradS);
  loaded.centerX = preferences.getUShort("center_x", loaded.centerX);
  loaded.centerY = preferences.getUShort("center_y", loaded.centerY);
  preferences.end();
  loaded.crc16 = crc16Ccitt(
      reinterpret_cast<const uint8_t *>(&loaded),
      offsetof(DriveConfigReport, crc16));
  if (validDriveConfig(loaded)) driveConfig = loaded;
}

void persistDriveConfigIfNeeded() {
  if (!driveConfigDirty) return;
  const DriveConfigReport config = snapshotDriveConfig();
  Preferences preferences;
  if (!preferences.begin("drive_teleop", false)) return;
  preferences.putUChar("flags", config.flags);
  preferences.putUShort("deadzone", config.deadzonePermille);
  preferences.putUShort("linear", config.linearMmS);
  preferences.putUShort("angular", config.angularMradS);
  preferences.putUShort("center_x", config.centerX);
  preferences.putUShort("center_y", config.centerY);
  preferences.end();
  driveConfigDirty = false;
}

class JoystickFeatureDevice final : public USBHIDDevice {
 public:
  JoystickFeatureDevice() {
    USBHID::addDevice(this, sizeof(JOYSTICK_FEATURE_DESCRIPTOR));
  }

  uint16_t _onGetDescriptor(uint8_t *buffer) override {
    memcpy(buffer, JOYSTICK_FEATURE_DESCRIPTOR,
           sizeof(JOYSTICK_FEATURE_DESCRIPTOR));
    return sizeof(JOYSTICK_FEATURE_DESCRIPTOR);
  }

  uint16_t _onGetFeature(uint8_t reportId, uint8_t *buffer,
                         uint16_t length) override {
    if (reportId == DRIVE_CONFIG_REPORT_ID) {
      const DriveConfigReport config = snapshotDriveConfig();
      const uint16_t copyLength =
          length < sizeof(config) ? length : sizeof(config);
      memcpy(buffer, &config, copyLength);
      return copyLength;
    }
    if (reportId != JOYSTICK_FEATURE_REPORT_ID) return 0;

    JoystickFeatureReport report = {};
    report.magic = JOYSTICK_FEATURE_MAGIC;
    report.version = JOYSTICK_FEATURE_VERSION;
    noInterrupts();
    report.x = joystickX;
    report.y = joystickY;
    report.buttons = joystickButtons;
    interrupts();
    report.crc16 = crc16Ccitt(
        reinterpret_cast<const uint8_t *>(&report),
        offsetof(JoystickFeatureReport, crc16));

    const uint16_t copyLength =
        length < sizeof(report) ? length : sizeof(report);
    memcpy(buffer, &report, copyLength);
    return copyLength;
  }

  void _onSetFeature(uint8_t reportId, const uint8_t *buffer,
                     uint16_t length) override {
    if (reportId != DRIVE_CONFIG_REPORT_ID ||
        length != sizeof(DriveConfigReport)) return;
    DriveConfigReport config;
    memcpy(&config, buffer, sizeof(config));
    if (!validDriveConfig(config)) return;
    portENTER_CRITICAL(&driveConfigMux);
    driveConfig = config;
    portEXIT_CRITICAL(&driveConfigMux);
    driveConfigDirty = true;
  }
};

USBHIDVendor hid(REPORT_SIZE, false);
JoystickFeatureDevice joystickFeature;

bool readRegister(TwoWire &bus, uint8_t device, uint8_t reg, uint8_t *data,
                  size_t length) {
  bus.beginTransmission(device);
  bus.write(reg);
  if (bus.endTransmission(false) != 0) {
    return false;
  }

  const size_t received = bus.requestFrom(device, length, true);
  if (received != length) {
    while (bus.available()) {
      bus.read();
    }
    return false;
  }
  for (size_t i = 0; i < length; ++i) {
    data[i] = bus.read();
  }
  return true;
}

AS5600ReadResult readAS5600(TwoWire &bus, uint16_t &rawAngle) {
  uint8_t status = 0;
  uint8_t angleBytes[2] = {};
  if (!readRegister(bus, AS5600_ADDRESS, AS5600_STATUS, &status, 1)) {
    return AS5600ReadResult::STATUS_READ_FAILED;
  }
  if (!(status & AS5600_MAGNET_DETECTED)) {
    return AS5600ReadResult::MAGNET_NOT_DETECTED;
  }
  if (!readRegister(bus, AS5600_ADDRESS, AS5600_RAW_ANGLE_HIGH, angleBytes,
                    2)) {
    return AS5600ReadResult::ANGLE_READ_FAILED;
  }
  rawAngle = ((static_cast<uint16_t>(angleBytes[0]) & 0x0F) << 8) |
             angleBytes[1];
  return AS5600ReadResult::OK;
}

bool selectTCA9548AChannel(uint8_t channel) {
  if (channel >= 8) {
    return false;
  }
  Wire.beginTransmission(TCA9548A_ADDRESS);
  Wire.write(static_cast<uint8_t>(1U << channel));
  return Wire.endTransmission(true) == 0;
}

AS5600ReadResult readMultiplexedAS5600(uint8_t channel, uint16_t &rawAngle) {
  if (!selectTCA9548AChannel(channel)) {
    return AS5600ReadResult::TCA_SELECT_FAILED;
  }
  return readAS5600(Wire, rawAngle);
}

uint16_t readAnalog12(uint8_t pin) {
  uint32_t sum = 0;
  for (uint8_t sample = 0; sample < ANALOG_SAMPLE_COUNT; ++sample) {
    sum += analogRead(pin);
  }
  const uint32_t average =
      (sum + ANALOG_SAMPLE_COUNT / 2) / ANALOG_SAMPLE_COUNT;
  return static_cast<uint16_t>(average > 4095 ? 4095 : average);
}

void fillAndSendReport() {
  ArmReport report = {};
  report.magic = REPORT_MAGIC;
  report.version = PROTOCOL_VERSION;
  report.sequence = sequenceNumber++;
  report.timestampMs = millis();
  uint16_t sensorDiagnostics = 0;

  for (uint8_t joint = 0; joint < AS5600_COUNT; ++joint) {
    uint16_t reading = 0;
    const AS5600ReadResult result = readMultiplexedAS5600(joint, reading);
    sensorDiagnostics |=
        (static_cast<uint16_t>(result) & 0x07U) << (joint * 3);
    if (result == AS5600ReadResult::OK) {
      lastRaw[joint] = reading;
      report.status |= 1U << joint;
    }
    report.raw[joint] = lastRaw[joint];
  }

  joystickX = readAnalog12(JOYSTICK_X_PIN);
  joystickY = readAnalog12(JOYSTICK_Y_PIN);

  noInterrupts();
  report.encoderPosition = encoderPosition;
  interrupts();
  report.encoderButtons = encoderButtonPressed ? 0x01 : 0x00;
  report.encoderClickCount = encoderClickCount;
  // Protocol v4 keeps these bytes after the CRC. Pack five 3-bit sensor
  // results into the first two bytes and identify the diagnostic layout in
  // the third. Existing hosts that ignore reserved bytes remain compatible.
  report.reserved[0] = static_cast<uint8_t>(sensorDiagnostics & 0xFFU);
  report.reserved[1] = static_cast<uint8_t>((sensorDiagnostics >> 8) & 0xFFU);
  report.reserved[2] = SENSOR_DIAGNOSTICS_VERSION;

  report.crc16 = crc16Ccitt(
      reinterpret_cast<const uint8_t *>(&report), offsetof(ArmReport, crc16));
  hid.write(reinterpret_cast<const uint8_t *>(&report), sizeof(report));
}

float normalizeJoystickAxis(uint16_t raw, uint16_t center) {
  if (raw >= center) {
    return static_cast<float>(raw - center) / (4095.0f - center);
  }
  return static_cast<float>(static_cast<int32_t>(raw) - center) / center;
}

float applyDeadzone(float value, float deadzone) {
  const float magnitude = fabsf(value);
  if (magnitude <= deadzone) return 0.0f;
  const float scaled = constrain((magnitude - deadzone) / (1.0f - deadzone),
                                 0.0f, 1.0f);
  return value < 0.0f ? -scaled : scaled;
}

void sendDirectDriveCommand() {
  if (!espNowReady) return;
  const DriveConfigReport config = snapshotDriveConfig();
  float x = normalizeJoystickAxis(joystickX, config.centerX);
  float y = normalizeJoystickAxis(joystickY, config.centerY);
  if (config.flags & DRIVE_FLAG_INVERT_X) x = -x;
  if (config.flags & DRIVE_FLAG_INVERT_Y) y = -y;
  const float deadzone = config.deadzonePermille * 0.001f;
  x = applyDeadzone(constrain(x, -1.0f, 1.0f), deadzone);
  y = applyDeadzone(constrain(y, -1.0f, 1.0f), deadzone);
  const float magnitude = sqrtf(x * x + y * y);
  if (magnitude > 1.0f) {
    x /= magnitude;
    y /= magnitude;
  }

  const bool deadmanReleased =
      (config.flags & DRIVE_FLAG_DEADMAN) && !joystickButtonPressed;
  if (deadmanReleased) x = y = 0.0f;

  DirectDrivePacket packet = {};
  packet.magic = ESPNOW_MAGIC;
  packet.version = ESPNOW_VERSION;
  packet.flags =
      (config.flags & DRIVE_FLAG_ENABLED) ? DRIVE_FLAG_ENABLED : 0;
  packet.sequence = driveSequence++;
  packet.linearMmS = static_cast<int16_t>(lroundf(x * config.linearMmS));
  packet.angularMradS =
      static_cast<int16_t>(lroundf(-y * config.angularMradS));
  packet.crc16 = crc16Ccitt(
      reinterpret_cast<const uint8_t *>(&packet),
      offsetof(DirectDrivePacket, crc16));
  esp_now_send(ESPNOW_BROADCAST_ADDRESS,
               reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));
}

void setupEspNow() {
  WiFi.mode(WIFI_STA);
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) return;
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, ESPNOW_BROADCAST_ADDRESS, sizeof(peer.peer_addr));
  peer.channel = ESPNOW_CHANNEL;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  espNowReady = esp_now_add_peer(&peer) == ESP_OK;
}

}  // namespace

void setup() {
  // Bring up USB before touching any sensor buses. Besides making the arm
  // visible to the host immediately, this keeps a missing or miswired sensor
  // from preventing the HID interface from enumerating.
  USB.manufacturerName("Leader Arm Project");
  USB.productName("Leader Arm Sensors");
  USB.serialNumber("LEADERARM-001");
  hid.begin();
  USB.begin();
  loadDriveConfig();
  setupEspNow();

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, 100000);
  Wire.setTimeOut(20);

  analogReadResolution(12);
  analogSetPinAttenuation(JOYSTICK_X_PIN, ADC_11db);
  analogSetPinAttenuation(JOYSTICK_Y_PIN, ADC_11db);

  pinMode(ENCODER_CLK_PIN, INPUT_PULLUP);
  pinMode(ENCODER_DT_PIN, INPUT_PULLUP);
  pinMode(ENCODER_SW_PIN, INPUT_PULLUP);
  previousEncoderState =
      (digitalRead(ENCODER_CLK_PIN) << 1) | digitalRead(ENCODER_DT_PIN);
  encoderButtonRaw = digitalRead(ENCODER_SW_PIN) == LOW;
  encoderButtonPressed = encoderButtonRaw;
  encoderButtonChangedMs = millis();
  pinMode(JOYSTICK_SW_PIN, INPUT_PULLUP);
  joystickButtonRaw = digitalRead(JOYSTICK_SW_PIN) == LOW;
  joystickButtonPressed = joystickButtonRaw;
  joystickButtons = joystickButtonPressed ? 0x01 : 0x00;
  joystickButtonChangedMs = millis();
  attachInterrupt(digitalPinToInterrupt(ENCODER_CLK_PIN), handleEncoderChange,
                  CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_DT_PIN), handleEncoderChange,
                  CHANGE);

  nextReportUs = micros();
}

void loop() {
  updateEncoderButton();
  updateJoystickButton();
  const uint32_t now = micros();
  if (static_cast<int32_t>(now - nextReportUs) >= 0) {
    nextReportUs += REPORT_INTERVAL_US;
    // Recover cleanly if a slow/missing I2C device made us miss a full period.
    if (static_cast<int32_t>(now - nextReportUs) >=
        static_cast<int32_t>(REPORT_INTERVAL_US)) {
      nextReportUs = now + REPORT_INTERVAL_US;
    }
    fillAndSendReport();
    sendDirectDriveCommand();
  }
  persistDriveConfigIfNeeded();
  delay(1);
}
