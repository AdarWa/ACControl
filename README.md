# ACControl

ACControl is a PlatformIO project for an ESP8266-based IR bridge that keeps a Gree air-conditioner in sync with Home Assistant. It exposes the AC features as native Home Assistant entities via MQTT, keeps the preferred state on-device using LittleFS, and handles IR transmission with the `IRremoteESP8266` library.

## Features
- IR control for Gree AC units using `IRremoteESP8266` and the Gree protocol helper
- Home Assistant discovery and state sync over MQTT using `ArduinoHA`
- Persistent storage of the last known AC state in LittleFS (`/ac_state.json`)
- Automatic IR resend after UI changes and manual "Send" button entity
- OTA firmware updates via the ArduinoOTA integration and an OTA-only rescue boot pin
- Robust Wi-Fi and MQTT reconnection logic with exponential backoff and watchdog-style restarts

## Hardware
- ESP8266 board (configured for the `espino` variant in `platformio.ini`)
- IR LED on GPIO4 (`D2`) with a suitable transistor driver
- Optional tactile switch on GPIO5 (`D1`) to boot into OTA-only mode when held low during reset

## Getting Started
1. **Install PlatformIO** in VS Code or via the CLI.
2. **Clone this repository** and open it with PlatformIO.
3. **Create `src/secrets.h`:**
   - Copy `src/secrets_template.h` to `src/secrets.h`.
   - Update the Wi-Fi credentials and MQTT username/password.
4. **Set the MQTT broker address:** Adjust the `BROKER_ADDR` define near the top of `src/main.cpp` to match your network.
5. **Build and upload:**
   - USB: `pio run -t upload`
   - OTA (after the first flash): `pio run -t upload --upload-port <device-ip>`
6. **Serial monitoring:** `pio device monitor` (defaults to 115200 baud as configured in `platformio.ini`).

## Home Assistant Entities
The firmware registers the following entities through MQTT discovery:
- Switches: `power`, `eco`, `ifeel`, `light`, `sleep`, `turbo`, `xfan`
- Numbers: `fan` (0-3), `temperature` (16-30 deg C)
- Selects: `mode`, `vertical_swing`, `horizontal_swing`
- Button: `send` for a manual IR blast
- Sensor: `wifi_rssi` for dBm signal strength

Each entity maps directly to the internal `ACState` structure in `src/main.cpp`, ensuring Home Assistant reflects the AC state after reboots or connectivity drops.

## Persistence & Auto-Send
- State snapshots are saved to LittleFS at `/ac_state.json`. The file is rewritten at most once every 3 seconds to reduce flash wear.
- Automatic IR transmission is triggered shortly after the last change unless `AUTO_SEND_DIRTY` is set to `true`, in which case state changes are queued until the `send` button entity is pressed.

## OTA Notes
- ArduinoOTA is always enabled when the device has network connectivity.
- Holding the OTA boot pin (GPIO5) low during reset enters OTA-only mode without controlling the AC, useful for recovery if normal operation is unstable.

## Project Layout
- `src/main.cpp` - Core firmware, MQTT/HA integration, IR handling, persistence helpers
- `src/secrets_template.h` - Template for Wi-Fi and MQTT credentials
- `platformio.ini` - PlatformIO environment configuration and library dependencies

## Troubleshooting
- Watch the serial log for Wi-Fi/MQTT backoff details and LittleFS persistence messages.
- If Wi-Fi outages last more than 15 minutes, the firmware performs a guarded restart after saving the current state to flash.
- Confirm the IR LED polarity and drive circuitry if the AC fails to respond; the firmware reports every IR transmit attempt on the serial console.

