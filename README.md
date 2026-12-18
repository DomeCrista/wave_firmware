# WAVE Firmware

Firmware for an **ESP32-S3 + SIM7670G LTE** telematics node that **passively listens to a vehicle CAN bus**, adds GNSS position, and publishes everything over **MQTT/TLS as Protobuf** to the companion backend, [wave_backend](https://github.com/DomeCrista/wave_backend).

> **Receive-only by design.** The MCP2515 is put in *Listen-Only* mode: the device never transmits, acknowledges or arbitrates on the vehicle bus.

```mermaid
flowchart LR
    CAR[Vehicle CAN bus<br/>500 kbit/s] -->|CAN-H / CAN-L| MCP[MCP2515<br/>listen-only]
    MCP -->|SPI + INT| ESP[ESP32-S3<br/>FreeRTOS tasks]
    GNSS[GNSS receiver<br/>inside SIM7670G] -->|AT over UART1| ESP
    ESP <-->|UART1 AT commands| MODEM[SIM7670G LTE modem<br/>native MQTT/TLS]
    MODEM -->|MQTT over TLS| BROKER[(MQTT broker)]
    BROKER --> BACKEND[wave_backend]
```

## Features

- **Passive CAN capture** with an MCP2515 (Listen-Only, 8 MHz crystal, 500 kbit/s, two hardware RX buffers + interrupt-driven read) and a bounded raw frame store; no DBC decoding on board – decoding is centralised in the backend.
- **Telemetry envelope v5** (Protobuf, nanopb): arbitrary standard/extended CAN IDs, 1 Hz coherent snapshots split in parts that respect the negotiated MQTT payload budget, with GNSS/network context, boot id, sequence numbers and timestamps.
- **LTE modem state machine** for the SIM7670G: serialized AT channel, registration/attach recovery, PDP context verification, operator/cooldown handling, QCRDY-storm protection.
- **Native modem MQTT over TLS** (`AT+CMQTT*`): CA certificate uploaded to the modem file system, offline queue (200 entries), reconnect with backoff, Last-Will `offline` message.
- **GNSS service** (position, speed, time) and time sync.
- **Self-diagnostics**: CAN controller health check and automatic recovery, task watchdog notes, device health, optional I²C bus audit, radio diagnostics topic.
- **Status LED** (WS2812) that tells network / MQTT / CAN state at a glance.
- **Serial logger** tool (`pio run -t seriallog`) with timestamped file logs.
- **Host-side tests** for the protocol parsers, modem state machines, MQTT service, CAN telemetry planner, etc. (`test/`).

## Hardware

| Part | Notes |
|---|---|
| **ESP32-S3 board with SIM7670G** | Developed on a Waveshare ESP32-S3 + SIM7670G LTE/GNSS board (`esp32-s3-devkitc-1`, 8 MB flash, octal PSRAM `qio_opi`). Any board exposing the modem UART and enough free GPIOs works after adjusting `include/board_pins.h`. |
| **MCP2515 CAN module** (with TJA1050 transceiver) | The module **must have an 8 MHz crystal** (many cheap modules ship with 16 MHz – then change the CNF timing in `src/mcp2515_spi_test.cpp`). 3.3 V logic is required: a 5 V module needs level shifting, or a 3.3 V-capable transceiver (e.g. SN65HVD230 variants). |
| SIM card (LTE) | Data plan with an APN of your operator. |
| LTE + GNSS antennas | Both are required for real use. |
| OBD-II breakout / tap | To reach CAN-H / CAN-L and a switched 12 V supply. |
| 12 V → 5 V buck converter | Automotive-grade, able to sustain the LTE modem current peaks (≥ 2 A recommended). |

## Wiring

| Signal | ESP32-S3 GPIO | Connected to |
|---|---|---|
| Modem UART TX (ESP → modem RX) | **GPIO18** | SIM7670G UART RX (on-board on the Waveshare module) |
| Modem UART RX (ESP ← modem TX) | **GPIO17** | SIM7670G UART TX (on-board) |
| SPI SCK | **GPIO4** | MCP2515 `SCK` |
| SPI MOSI | **GPIO5** | MCP2515 `SI` |
| SPI MISO | **GPIO6** | MCP2515 `SO` |
| SPI CS | **GPIO7** | MCP2515 `CS` |
| MCP2515 interrupt | **GPIO9** | MCP2515 `INT` (active low, falling edge, pull-up) |
| Status LED data | **GPIO38** | on-board WS2812 |
| I²C SDA / SCL (diagnostic audit only) | GPIO15 / GPIO16 | – |
| Power | 3V3 / GND | MCP2515 `VCC` (module must be 3.3 V logic) / `GND` |

On the vehicle side connect the module's **CAN-H** and **CAN-L** to the vehicle bus (e.g. OBD-II pins 6 and 14 on cars that expose the bus there) and share ground. Do **not** add a termination resistor on a bus that is already terminated (remove/open the module's 120 Ω jumper) so the tap stays as invisible as possible.

```text
 Vehicle CAN-H ───────────── CANH ┐
 Vehicle CAN-L ───────────── CANL │ MCP2515 module        ESP32-S3 + SIM7670G
 Vehicle GND   ───────────── GND  │  (8 MHz crystal)
                                  ├ SCK  ───────────────── GPIO4
                                  ├ SI   ───────────────── GPIO5
                                  ├ SO   ───────────────── GPIO6
                                  ├ CS   ───────────────── GPIO7
                                  ├ INT  ───────────────── GPIO9
                                  └ VCC  ───────────────── 3V3
 Vehicle +12 V (switched) ── buck 5 V ── 5 V/VIN of the board
```

> **Waveshare ESP32-S3 note:** on revision V2 of that board GPIO9 is shared with a camera data line. Keep the camera disconnected and its DIP switch **OFF** (the firmware logs a reminder at boot). All pins are overridable through build flags (`BOARD_*`, `WAVECAR_CAN_INT_GPIO`) – see `include/board_pins.h` and `include/can_int_pin.h`.

> **Safety:** you are connecting to a vehicle network. Use a high-impedance tap, never to *transmit* (the firmware cannot), fuse the 12 V line, and do it at your own risk. This project is provided without warranty.

## Configuration (what you must provide)

Nothing personal is stored in this repository. Before flashing you create **one git-ignored file**:

```bash
cp include/mqtt_secrets.local.h.example include/mqtt_secrets.local.h
```

```c
#define MQTT_BROKER_HOST "broker.example.com"   // your TLS-enabled MQTT broker
#define MQTT_BROKER_PORT 8883
#define MQTT_USERNAME    "your-mqtt-user"
#define MQTT_PASSWORD    "your-mqtt-password"
#define MODEM_APN        "your.operator.apn"     // APN of your SIM
```

| Item | Where | Default if omitted |
|---|---|---|
| Broker host / port | `MQTT_BROKER_HOST`, `MQTT_BROKER_PORT` | `broker.example.com` : 8883 (connection fails) |
| Credentials | `MQTT_USERNAME`, `MQTT_PASSWORD` | empty (a warning is logged) |
| SIM APN | `MODEM_APN` | `internet` |
| TLS CA certificate | `include/mqtt_ca.h` (`MQTT_CA_PEM`) | ISRG Root X1 (Let's Encrypt). Replace with the root/chain of **your** broker if it uses a different CA; max 3072 bytes per modem upload. |

The broker needs a user with permission to publish on `wavecar/v1/devices/<deviceId>/#`. The device id is derived from the MAC address of the board (`wc-xxxxxxxxxxxx`).

## Build & flash

Requires [PlatformIO](https://platformio.org/) (CLI or VS Code extension).

```bash
pio run -e esp32-s3-devkitc-1            # build
pio run -e esp32-s3-devkitc-1 -t upload  # flash over USB
pio device monitor                       # serial console (115200)
pio run -t seriallog                     # timestamped log file in logs/
```

Log verbosity is set with `-DAPP_LOG_LEVEL` (0 normal, 1 debug, 2 trace) in `platformio.ini`. The firmware version is generated at build time by `tools/fw_version.py`.

### Tests

The `test/` folder holds host-side tests (plain C++ assertions + Python for the serial logger tool); see the per-file comments for how each one is compiled. They are designed to run without hardware.

## MQTT interface

| Topic | Direction | Content |
|---|---|---|
| `wavecar/v1/devices/<id>/telemetry` | device → broker | Protobuf `TelemetryEnvelopeV5` (CAN raw frames + GNSS + network context) |
| `wavecar/v1/devices/<id>/diagnostics/radio` | device → broker | Radio/modem diagnostics |
| `wavecar/v1/devices/<id>/status` | device → broker | `online` / `offline` (Last Will) |
| `…/config`, `…/commands` | – | reserved, **never subscribed** (the device accepts no remote commands) |

The Protobuf schemas are in `proto/`, the generated nanopb sources are checked in under `lib/TelemetryProto` so no generator is needed to build (`tools/generate_nanopb.py` regenerates them). The backend counterpart that decodes the frames with a DBC file is [wave_backend](https://github.com/DomeCrista/wave_backend).

## Repository layout

| Path | What |
|---|---|
| `src/` | Firmware: `main.cpp`, `mcp2515_spi_test.cpp` (CAN service), `modem_manager.cpp`, `mqtt_service.cpp`, `telemetry_can.cpp`, `gnss_service.cpp`, … |
| `include/` | Headers, pin map, MQTT config, CA certificate, config template |
| `proto/`, `lib/` | `.proto` schemas; generated nanopb code and the nanopb library |
| `docs/` | Design notes (CAN RX, modem manager, MQTT, status LED, logging, …; mostly written in Italian) and `docs/project-context/` architecture overview |
| `test/` | Host tests |
| `tools/` | Version stamping, nanopb generation, serial logger |

## Disclaimer

Hobby/research project, not affiliated with any vehicle manufacturer. Reading data from a vehicle you do not own, or tampering with its bus, may be illegal where you live.

## License

[MIT](LICENSE) © DomeCrista
