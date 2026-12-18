# CODEBASE MAP

> "Dove guardo per modificare X?" Righe ≈ dimensione a HEAD `fe4eb32`. Usato-da = chi include/chiama.

## 1. Mappa per funzionalità (indice rapido)

| Voglio modificare… | File principali | Test |
|---|---|---|
| Pin, wiring | `include/board_pins.h`, `include/can_int_pin.h`, costanti SPI in `src/mcp2515_spi_test.cpp:28` | `test/run_can_tests.ps1` (override GPIO10) |
| Init/driver MCP2515, ISR, RX | `src/mcp2515_spi_test.cpp`, `include/mcp2515_spi_test.h`, `include/can_int_irq_probe.h` | `test/mcp2515_service_test.cpp` |
| Store ultimo frame per ID | `src/can_raw_store.cpp`, `include/can_raw_store.h` | `test/can_telemetry_test.cpp` |
| Telemetria v5 / partizionamento / politica ID inviati | `src/main.cpp` (`application_process`), `src/telemetry_can.cpp`, `include/can_telemetry_policy.h`, `src/telemetry_gnss.cpp`, `include/telemetry_network.h` | `test/can_telemetry_test.cpp` |
| Mapping segnali CAN (DBC), tempo, derivate, qualità | `src/driving/signal_bank.cpp` (tabella `definitions`), ID in `include/driving_acquisition.h:61` | `test/driving_engine_test.cpp` |
| Soglie e parametri Driving | `src/driving/config.cpp` (`Config::defaults`, `valid`, `hash`) | `test/driving_engine_test.cpp` |
| Macchina a stati componente | `src/driving/detector.cpp` | `test/driving_engine_test.cpp` |
| Arbitro, picchi, flag | `src/driving/aggregator.cpp` | `test/driving_engine_test.cpp` |
| Codec/invio manovre e Health | `src/driving/codec.cpp`, `src/driving/outbox.cpp`, `src/driving/runtime.cpp` | `test/driving_engine_test.cpp`, `test/driving_queue_test.cpp` |
| Code MQTT | `src/mqtt_publisher.cpp`, `include/mqtt_publisher.h` | `test/mqtt_queue_psram_test.cpp`, `test/driving_queue_test.cpp` |
| Sessione MQTT / comandi CMQTT | `src/mqtt_service.cpp`, `include/mqtt_config.h`, `src/mqtt_config.cpp` | `test/mqtt_service_test.cpp` |
| LTE / AT / recovery / QCRDY | `src/modem_manager.cpp`, `include/modem_manager.h`, `include/modem_protocol.h`, `include/modem_config.h` | `test/modem_*_test.cpp`, `test/qcrdy_storm_test.cpp`, `test/manual_protocol_test.cpp` |
| CSQ/COPS nel payload | `include/mobile_network_cache.h` | `test/mobile_network_test.cpp` |
| GNSS | `src/gnss_service.cpp`, `src/gnss_time.cpp` | `test/gnss_service_test.cpp` |
| LED | `src/status_led_service.cpp`, `src/status_led_driver.cpp`, `include/status_led_*.h` | `test/status_led_*_test.cpp` |
| Log e diagnostica | `include/app_log.h`, `src/diagnostic_logger.cpp`, `include/diagnostic_history.h` | `test/diagnostic_logger_test.cpp` |
| I2C / MAX17048 | `src/i2c_diagnostics.cpp` | `test/i2c_diagnostics_test.cpp` |
| Salute ESP32 (CPU/RAM/flash/temperatura) e modulo SIM (`AT+CBC`, `AT+CPMUTEMP`), versione firmware | `include/device_health.h`, `src/device_health.cpp`, `include/modem_health_cache.h`, `tools/fw_version.py`, `proto/device_health.proto` | `test/mobile_network_test.cpp` |
| Schema Protobuf | `proto/*.proto` → `tools/generate_nanopb.py` → `lib/TelemetryProto/src` | tutti i test che codificano |
| Build/flag | `platformio.ini` | — |

## 2. Albero del repository

```
wave_firmware/
├─ platformio.ini            Env esp32-s3-devkitc-1 (default) e can-int-diagnostic; build_flags; lib_deps NeoPixel
├─ src/                      Sorgenti firmware (compilati tutti nell'env default)
├─ include/                  Header (molti contengono implementazioni inline)
├─ lib/nanopb/               nanopb vendorizzato (runtime)
├─ lib/TelemetryProto/src/   Binding nanopb GENERATI da proto/ — non modificare a mano
├─ proto/                    Contratti Protobuf (sorgente di verità del wire format)
├─ test/                     Test host g++ + stub ESP-IDF/Arduino + test Python + runner .ps1
├─ tools/                    Script Python (logger seriale, nanopb)
├─ docs/                     Rapporti tecnici storici per area + project-context/ (questa KB)
├─ logs/                     Output logger seriale (ignorato da git tranne .gitkeep)
└─ firmware_backups/         (gitignored) .bin/.elf salvati prima di cambi importanti — NON sorgente
```

## 3. `src/`

| File | Righe | Responsabilità | Usato da | Dipendenze |
|---|---|---|---|---|
| `main.cpp` | 175 | `setup()`/`loop()`, task Diagnostics, produzione telemetria v5 1 Hz | entry point | quasi tutti i moduli |
| `mcp2515_spi_test.cpp` | 818 | **Servizio CAN di produzione** (nome storico "spi_test"): init, ISR, task CanRx, recovery IRQ, summary log | main | SPI, can_raw_store, driving_acquisition, can_int_* |
| `can_raw_store.cpp` | 94 | Store hash ultimo frame per ID + HLL | mcp2515, telemetry_can, driving/runtime | — |
| `telemetry_can.cpp` | 108 | `CanSnapshotBatcher`: snapshot, planning parti, callback nanopb | main | nanopb, mqtt_config |
| `telemetry_gnss.cpp` | 48 | `captureGnss` per V4/V5 | main | gnss_service |
| `driving/config.cpp` | 89 | Default soglie (unità fisiche), invarianti, hash FNV-1a | engine, runtime, test | types |
| `driving/signal_bank.cpp` | 231 | Decodifica 6 ID → 10 canali, periodo mediano, lookahead, `dt = n·P`, derivate, qualità, perdite | engine | config |
| `driving/detector.cpp` | 126 | FSM componente IDLE/PENDING/ACTIVE, metriche e conferme dei 4 tipi | engine, aggregator | config |
| `driving/aggregator.cpp` | 253 | Arbitro manovre, principale/severità, picchi da TickHistory, flag, posizione/UTC | engine | detector, signal_bank |
| `driving/engine.cpp` | 70 | Coda pending con lag, ordine del tick, composizione | runtime, test | aggregator |
| `driving/codec.cpp` | 260 | Encode nanopb riepilogo/chunk delta/Health, pianificazione chunk ≤ 1100 B | outbox | driving_v3.pb |
| `driving/outbox.cpp` | 48 | Politica di invio (capacità, ordine, TRACE_DROPPED) via `PacketSink` | runtime, test | codec |
| `driving/runtime.cpp` | 196 | Task Driving, GNSS → `Environment`, MQTT → `PacketSink`, Health, log DRIVE | main (`driving::begin`) | modem_manager, mqtt_publisher, can_raw_store |
| `modem_manager.cpp` | 1184 | UART1, FSM LTE, QCRDY, scheduling AT (MQTT/GNSS/CSQ/COPS) | main, telemetry, diagnostics, driving | gnss, mqtt_service, led, history |
| `mqtt_service.cpp` | 406 | FSM sessione MQTT su AT, backlog drain metrics | modem_manager | mqtt_publisher, led |
| `mqtt_publisher.cpp` | 355 | Coda normale + coda driving PSRAM, ack, tracking epoch per LED | mqtt_service, main, driving | nanopb, led, gnss_config |
| `mqtt_config.cpp` | 12 | device_id/client_id/topic da MAC | mqtt_service | — |
| `gnss_service.cpp` | 339 | Parser CGNSSINFO/CGPSINFO, FSM potenza/fix, metriche | modem_manager | gnss_time |
| `gnss_time.cpp` | 34 | Data/ora GNSS → epoch ms UTC | gnss_service | — |
| `status_led_service.cpp` | 94 | Policy stati/colore LED | molti | — |
| `status_led_driver.cpp` | 43 | Task LED + NeoPixel | — | Adafruit NeoPixel |
| `diagnostic_logger.cpp` | 149 | Riepilogo 60 s, incident snapshot, check stack | main | modem_manager, history |
| `i2c_diagnostics.cpp` | 127 | Scan I2C, MAX17048, stato linee SDA/SCL | main, modem_manager (snapshot) | Wire |
| `can_int_diagnostic.cpp` | 104 | Firmware **standalone** di diagnosi pin INT (solo env `can-int-diagnostic`) | — | can_int_irq_probe |

## 4. `include/` (solo header non ovvi)

| Header | Contenuto |
|---|---|
| `app_log.h` | Macro `APP_LOG_*`, livelli, lista tag |
| `board_pins.h` | Pin modem/LED/I2C (override con `-D`) |
| `can_int_pin.h` | **Unico** punto di assegnazione INT MCP2515 (`WAVECAR_CAN_INT_GPIO`, default GPIO9) |
| `can_int_irq_probe.h` / `can_int_irq_evidence.h` | Cattura registri GPIO in ISR (diagnostica storm) |
| `cooperative_task_budget.h` | Budget tempo/turni → pausa forzata (CanRx, Driving) |
| `driving/*.h` | Driving v3: `types.h` (Observation, Channel, TickSample, Maneuver, Environment), `config.h`, `signal_bank.h`, `detector.h`, `tick_history.h`, `aggregator.h`, `engine.h`, `codec.h`, `outbox.h`, `runtime.h` |
| `driving_acquisition.h` | `ObservationQueue` + whitelist 6 ID (inline) |
| `modem_protocol.h` | Parser righe AT, CEREG, CGDCONT, backoff (header-only, testabile) |
| `modem_config.h` | Tempi bootstrap e QCRDY |
| `mobile_network_cache.h` | Parsing CSQ/COPS → protobuf mobile (inline) |
| `telemetry_network.h` | Mappatura stato modem/MQTT → `NetworkHealth` |
| `diagnostic_history.h` | Ring ultimi 20 AT, metriche, coda incident |
| `gnss_service.h` | `gnss_config::*` (stabilità rete 1500 ms, poll 1000 ms, freshness 5000 ms) |
| `status_led_service.h` | Macro `STATUS_LED_*`, `PublishLedMetadata` |

## 5. `test/`

- Runner: `run_host_tests.ps1` (completo: invoca anche driving, CAN, LED), `run_driving_tests.ps1`, `run_can_tests.ps1`, `run_status_led_tests.ps1`.
- Stub host: `test/host/` (FreeRTOS, esp_log, uart, heap_caps…), `test/can_host/` (SPI, GPIO, registri), `test/can_int_host/`, `test/led_host/`.
- Fixture: `test/v5_host_codec.h`. Driving v3 usa frame CAN sintetici generati nel test (nessun fixture v2).
- Python: `test_driving_partitions.py` (layout partizioni default_8MB), `test_loop_stack_budget.py` (frame stack da `-fstack-usage`, richiede build firmware), `test_serial_logger.py`.

## 6. `tools/`

| Script | Scopo | Tocca altri repo? |
|---|---|---|
| `serial_logger.py` + `seriallog_target.py` | `pio run -t seriallog`: console + file di sessione in `logs/` | no |
| `generate_nanopb.py` | Rigenera `lib/TelemetryProto/src` | no |

## 7. `docs/` storici (approfondimenti per area)

CAN: `can_rx.md`, `can_interrupt_storm.md`, `can_task_watchdog.md`, `can_driving_load.md`,
`can_int_gpio9_stack.md`, `gpio8_disconnected_diagnosis.md`, `mcp2515_first_boot_analysis.md` (non tracciato in git).
Driving v3 (attuale): `driving-v3/` (README e stato, requisiti e logica, architettura, contratto wire, piano di pulizia). `driving_can_sources.json` (provenienza segnali DBC).
Driving v2 (rimosso, solo storico): `archive/driving-v2/` (`driving_analytics.md`, `driving_backend_contract.md`, `driving-v2-contract.md`, `driving_validation.md`).
Modem/rete: `modem_manager.md`, `modem_startup_review.md`, `modem_robustness_review.md`, `mobile_network.md`, `mqtt.md`, `sim7670g_modem_spec.txt`.
Altro: `gnss_service.md`, `status_led.md`, `led_status_v5.md`, `logging.md`, `serial_logger.md`, `diagnostics_stack.md`, `i2c_diagnostics.md`.
> I documenti storici possono contenere riferimenti superati (es. GPIO8). In caso di conflitto vale il codice.
