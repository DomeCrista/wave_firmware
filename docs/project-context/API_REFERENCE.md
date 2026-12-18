# API REFERENCE

> Il firmware non espone endpoint HTTP. Le sue "API" sono: **topic MQTT** (uscita), **interfaccia AT** verso il modem,
> **SPI** verso MCP2515, **console seriale** e le **API C++ interne** tra moduli. Legenda [C]/[D]/[V] in [PROJECT_OVERVIEW.md](PROJECT_OVERVIEW.md).

## 1. MQTT (uscita verso il backend)

Broker: `broker.example.com:8883`, TLS 1.2, user/password (`include/mqtt_config.h`) [C]. Sequenza AT: `CMQTTACCQ=0,"<id>",1` → (una volta per reset modem) `CCERTDOWN="wave-ca.pem",<len>` + PEM dopo `>` → `CSSLCFG` sslversion=3, authmode=1, ignorelocaltime=0, negotiatetime=60, cacert, enableSNI=1 → `CMQTTSSLCFG=0,0` → … → `CMQTTCONNECT=0,"tcp://host:8883",60,1,"user","pass"` (URL resta `tcp://`; credenziali oscurate nei log da `redactedCommand` in `src/modem_manager.cpp`) [C].
MQTT 3.1.1, clean session, keepalive 60 s, client id `wavecar-<device_id>`. Nessuna sottoscrizione [C].

| Topic (`<id>` = `wc-<mac>`) | Payload | QoS | Retain | Frequenza | Produttore |
|---|---|---|---|---|---|
| `wavecar/v1/devices/<id>/telemetry` | `telemetry.TelemetryEnvelopeV5` binario | 0 | no | 1 epoch ogni 660 ms, N parti | `src/main.cpp` |
| `wavecar/v1/devices/<id>/driving/maneuvers` | `driving_v3.DrivingPacket` binario, ≤ 1100 B | 0 | no | a fine manovra (riepilogo + chunk traccia) + health 60 s | `src/driving/runtime.cpp` (`refreshIdentity`) |
| `wavecar/v1/devices/<id>/status` | testo `online` / LWT `offline` | 1 | sì (LWT retain non verificato) | a ogni connessione | `src/mqtt_service.cpp` |
| `wavecar/v1/devices/<id>/diagnostics/radio` | `RadioDiagnosticsEnvelope` | 1 | no | **mai** (nessun chiamante) | — |
| `.../config`, `.../commands` | — | — | — | riservati, **mai sottoscritti** | — |

Regole per i consumer (dai contratti in `docs/`):
- Dispatch su `schema_version` prima della validazione; v5 accetta qualsiasi ID standard/extended (backend_migration/README.md).
- Payload telemetria fino a 4096 B dopo negoziazione (limite backend HEX 8192).
- Driving v3: rifiutare `schema_version` ≠ 3, device_id diverso dal topic, enum fuori contratto; `boot_id`/id come unsigned 64 senza conversione float; deduplica per `(device_id, boot_id, maneuver_id[, chunk_index])` ([03_CONTRATTO_WIRE §5-6](../driving-v3/03_CONTRATTO_WIRE.md)). Il topic v1 `driving/events` non è più pubblicato dal firmware.
- Retry e duplicati: QoS0, ma il firmware ritrasmette lo stesso payload/ID dopo errori AT finché non ottiene `+CMQTTPUB: 0,0` → il backend deve deduplicare [D].

## 2. Interfaccia AT verso SIM7670G (UART1 GPIO18 TX / GPIO17 RX, 115200 8N1)

Riferimento: `docs/sim7670g_modem_spec.txt`, `docs/modem_manager.md`. Tutti i comandi partono da `ModemTask` [C].

| Area | Comandi | Timeout |
|---|---|---|
| Bootstrap | `AT`, `AT+CMEE=2`, `AT+CFUN?` | 1–5 s |
| SIM/APN | `AT+CPIN?`, `AT+CGDCONT?`, `AT+CGDCONT=1,"IP","internet"` | 5–6 s |
| Registrazione | `AT+CEREG=2`, `AT+CEREG?`, `AT+CGATT?`, `AT+COPS=0` (120 s), `AT+CEER` | 5 s |
| Dati | `AT+CSOCKSETPN=1,1`, `AT+NETOPEN` (120 s), `AT+NETOPEN?` | |
| Radio | `AT+CFUN=0`, `AT+CFUN=1` | 15 s |
| Qualità rete | `AT+CSQ` (10 s), `AT+COPS?` (60 s) | 3–5 s |
| Salute modulo SIM7670G | `AT+CBC` → `+CBC: 4.248V` (**prima di ogni publish MQTT**, e ogni 5 s se non si pubblica), `AT+CPMUTEMP` → `+CPMUTEMP: 31` (5 s, sfasato di 2,5 s) | 3 s |
| GNSS | `AT+CGNSSPWR?`, `AT+CGNSSPWR=1`, `AT+CGNSSINFO` / `AT+CGPSINFO` | 3–10 s |
| MQTT | `ATE0`, `AT+CMQTTDISC/REL/STOP/START/ACCQ/CFG/PAYLOAD=?/WILLTOPIC/WILLMSG/CONNECT/TOPIC/PAYLOAD/PUB` | fino a 130 s (CONNECT) |

URC gestiti: `QCRDY`, `+CEREG:`, `+NETOPEN:`, `+CMQTTCONNLOST:`, `+CMQTTNONET`, risultati asincroni `+CMQTT*:`; prompt `>` per input binari.

## 3. SPI verso MCP2515 (SCK 4, MOSI 5, MISO 6, CS 7, 8 MHz, mode 0; INT GPIO9)

Comandi usati [C]: RESET `0xC0`, READ `0x03`, WRITE `0x02` (allowlist), BIT MODIFY `0x05` (allowlist), READ RX BUFFER `0x90`/`0x94`.
Nessun comando TX/RTS. Dettagli: [BUSINESS_LOGIC.md §1](BUSINESS_LOGIC.md).

## 4. Console seriale (USB, 115200)

Log ESP-IDF con tag: `APP SYS NET MODEM AT MQTT GNSS I2C INCIDENT CAN CAN-SCHED CAN-IRQ DRIVE LED` [C: `include/app_log.h`; `LED` usato in main ma non in lista tag].
Livello da `APP_LOG_LEVEL` (0 NORMAL, 1 DEBUG, 2 TRACE con raw AT). Cattura su PC: `pio run -t seriallog` (`tools/serial_logger.py`, file in `logs/`).

## 5. API C++ interne principali (contratti tra moduli)

| API | Thread-safety / chi può chiamarla |
|---|---|
| `bool runMcp2515SpiTest()` / `void tickMcp2515(uint32_t)` / `Mcp2515Status mcp2515Status()` | init una volta da setup; tick dal loop (solo RAM); status da qualunque task |
| `CanRawStore& canRawStore()`; `receive()` (solo CanRx), `snapshot()` (qualunque) | spinlock interno |
| `driving::acquisition()` / `driving::receive(obs)` (`include/driving_acquisition.h`) / `driving::begin(boot_id)` (`include/driving/runtime.h`) | receive solo da CanRx; begin una volta |
| `driving::Engine::observe/advance/popClosed` (`include/driving/engine.h`) | solo task Driving (o test host); `Environment` (GNSS) e `PacketSink` (trasporto) iniettati |
| `driving::Outbox::sendManeuver/sendHealth` (`include/driving/outbox.h`) | solo task Driving; un `driving_v3_DrivingPacket` scratch (~7 KiB) fuori stack |
| `ModemManager::instance()`: `begin()`, `snapshot()`, `networkSnapshots()`, `gnssSnapshot()`, `gnssMetrics()`, `mqtt()`, `request()` | lettura da qualunque task; scritture interne solo da ModemTask |
| `MqttPublisher::telemetry(cfg, V5, oldest, led)` / `drivingEvent(topic, data, n, token, uptime, summary)` / `drivingWritable()` / `drivingAdmits(packets, bytes)` | producer non bloccanti, qualunque task (non ISR); `drivingAdmits` = spazio evidenze per un'intera manovra, suggerimento per un solo producer |
| `MqttPublisher::peek/acknowledge/failed/confirmed/setPayloadLimit` | **solo ModemTask** |
| `MqttService::next/onUrc/complete/inputWritten` | **solo ModemTask** |
| `GnssService` writer (`start/next/complete/suspend`) | **solo ModemTask**; `snapshot/metrics` ovunque |
| `StatusLedService::on*/notify*/setError` | qualunque task, non ISR |
| `diagnostics::requestIncident(Incident)` | qualunque task; stampa nel task Diagnostics |

## 6. Integrazioni esterne

| Sistema | Ruolo | Note |
|---|---|---|
| HiveMQ public broker | trasporto MQTT | pubblico, senza auth [C] |
| Rete operator | APN `internet` hardcoded [C] | |
| Backend `../wave_backend` | consumer MQTT, decoder DBC, SQLite, GUI | fuori repo; deve implementare lo stream `driving_v3` (doc 3 §6). I tool v2 di consegna/parità sono stati rimossi [C] |
