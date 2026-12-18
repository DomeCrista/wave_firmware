# DATA MODEL

> Il firmware **non ha database né persistenza su flash** [C]: tutto lo stato è in RAM interna o PSRAM e si perde al reboot.
> Il "modello dati" è composto da (1) strutture runtime in memoria e (2) contratti Protobuf sul filo.
> Il database (SQLite) vive nel backend `../wave_backend` [V — non presente in questo repo].

## 1. Contratti Protobuf (`proto/` → `lib/TelemetryProto/src/*.pb.{c,h}`)

Rigenerazione: `python tools/generate_nanopb.py` (nanopb 0.4.9.1 + grpcio-tools). I binding generati sono **versionati**: rigenerarli e committarli insieme al `.proto`.

### 1.1 `telemetry.proto` (package `telemetry`)

| Messaggio | Uso | Stato |
|---|---|---|
| `TelemetryEnvelope` (v3), `TelemetryEnvelopeV4` | legacy; V4 ha ancora un overload `MqttPublisher::telemetry` e `captureGnss` | non prodotti dal firmware corrente [C] |
| **`TelemetryEnvelopeV5`** | messaggio pubblicato ogni epoch/parte | **corrente** [C] |
| `GpsData` | fix GNSS con flag `*_valid` per ogni campo opzionale | [C] |
| `CanHealth`, `CanStoreHealth` | contatori RX/store | [C] |
| `NetworkHealth` | stato rete sintetico (`NetworkState`) + contatori publish | [C] |
| `RawCanFrameV5` | `can_id, data(≤8), last_seen_uptime_ms, dlc, extended, rtr` | [C] |
| `BatteryData` (campo 19) | dati MAX17048 | **mai popolato** dal firmware [C] |

`TelemetryEnvelopeV5` — campi chiave [C]: `schema_version=5` (1), `device_id` (2), `boot_id` (4), `sequence_number` (5, per parte),
`uptime_ms` (6), `utc_timestamp_ms`/`utc_valid` (7/8), `gps` (12), `can_health` (13), `network_health` (14), `mobile_network` (17),
`battery` (19), `raw_frames` (20, callback nanopb), `snapshot_id` (21), `part_index` (22, 0-based), `part_count` (23),
`snapshot_frame_count` (24), `snapshot_uptime_ms` (25), `store_health` (26).
**Tag riservati, mai riusare**: 11, 15, 16, 18 e nomi `measurements`, `dbc_measurements` [C].
`firmware_version` è valorizzato da `WAVECAR_FW_VERSION` (`git describe --tags --always --dirty`, ≤23 car., iniettato da `tools/fw_version.py`; `unknown` senza git) [C: `src/main.cpp`]. `vehicle_id` e `dbc_sha256` esistono ma il firmware non li valorizza [C].
`can_snapshot_mode` (campo **28**, additivo, `CAN_SNAPSHOT_FULL`=0 / `CAN_SNAPSHOT_PARTIAL`=1): in PARTIAL `raw_frames` contiene solo gli ID sempre inviati e quelli cambiati; `snapshot_frame_count` conta i frame **inviati**, `store_health.stored_ids` il totale osservato; gli ID omessi sono invariati e ancora validi [C].
`device_health` (campo **27**, additivo, `health.DeviceHealth`) [C]: `esp` (CPU load per core ×10, temperatura die ×10 °C, heap/PSRAM, flash/partizione/immagine, reset reason) e `modem` (tensione mV da `AT+CBC`, temperatura °C da `AT+CPMUTEMP`, ciascuna con `mobile.Observation`). Contratto in `proto/device_health.proto` (§1.5).

Identità parte lato backend [D]: `(device_id, boot_id, snapshot_id, part_index)`; `sequence_number` è per-boot e cresce di 1 per ogni parte.

### 1.2 `driving_v3.proto` (package `driving_v3`) — schema wire **3**, detector 3

Contratto completo e motivazioni: [docs/driving-v3/03_CONTRATTO_WIRE.md](../driving-v3/03_CONTRATTO_WIRE.md). Binding: `lib/TelemetryProto/src/driving_v3.pb.*` [C].

`DrivingPacket`: `schema_version=3`, `device_id`, `boot_id` (fixed64), `packet_sequence` (monotono nel boot, tutti i pacchetti), `detector_version=3`,
`config_hash` (fixed32, FNV-1a di `Config`), `oneof body { maneuver=10 | trace=11 | health=12 }` [C].

- `ManeuverSummary`: id, `start_us` (monotono di boot), durata, `primary_type`, severità (max componenti), `quality_flags`, `start_utc_ms?`,
  posizioni inizio/fine (`lat_e7/lon_e7`, età fix, `hdop_x10?`), `components[≤8]` (tipo, severità, offset/durata/picco, soglia, `signal_gap`),
  `Peaks` (velocità inizio/fine/max, arresto, partenza, decel/accel max, laterale, jerk, sterzo, inversioni, freno, pedale, rpm, marce),
  `trace_chunk_count`, `trace_sample_count`, `trace_period_ms`, `trace_pre_ms`, `continues_maneuver_id?`, `missed_samples`.
- `TraceChunk`: id manovra, indice/conteggio chunk, `first_sample`, `sample_count`, 9 canali `sint32` delta-codificati (primo assoluto)
  in unità intere (speed 0,1 km/h · accel 0,01 m/s² · yaw/sterzo/freno 0,1 · pedale 0,5 % · rpm 1 · marcia 1), `invalid_mask` (vuota = tutto valido).
- `Health`: intervallo, rx, drop coda, overflow controller, late, backlog tick, manovre chiuse/perse, tracce perse, errori encode,
  `rejected_components[4]`, `SignalHealth[10]` (stale, invalid, implausible, missed, periodo stimato, gap max), `DetectorConfig` completa, `config_invalid`.

`quality_flags` (`include/driving/types.h`): SIGNAL_GAP 1, QUEUE_LOSS 2, TRUNCATED 4, TRACE_PARTIAL 8, TRACE_DROPPED 16, NO_POSITION 32, NO_UTC 64, COMPONENTS_OVERFLOW 128.
Identità: manovra `(device_id, boot_id, maneuver_id)`; chunk = manovra + `chunk_index`; perdite rilevabili da `packet_sequence`.
Caso peggiore verificato da test: `ManeuverSummary` e `Health` ≤ 1100 B (nanopb max 538 / 758 B); i chunk vengono riempiti fino a 1100 B.

Storico: lo schema v1 `driving_events.proto` (Driving v2) non è più nel firmware; il backend ne conserva la copia per decodificare lo storico.

### 1.3 `mobile_network.proto` (package `mobile`)

`MobileNetworkData{schema_version=2, power: ReceivedPower, connection: ConnectionTechnology}`; ogni parte ha `Observation`
(attempt/observed uptime, `QueryStatus`, `AbsenceReason`, `invalidated`). RSSI = −113 + 2·CSQ dBm (CSQ 99 = sconosciuto);
tecnologia da AcT di `+COPS?` (7 = 4G) [C: `include/mobile_network_cache.h`].

### 1.5 `device_health.proto` (package `health`, schema_version 1)

`DeviceHealth{schema_version, esp: EspHealth, modem: ModemHealth}`; campi assenti = `optional` senza presenza, mai zeri finti [C].
- `EspHealth`: `cpu_freq_mhz`; `cpu_load_core0/1_x10` (0..1000 = 0,0..100,0 %, tempo non-idle sulla finestra ≥ 0,5 s tra due epoch; assente al primo epoch); `temperature_c_x10` (sensore interno del die, rinfrescato ogni 5 s); `heap_total/free/min_free/largest_block` (RAM interna); `psram_total/free`; `flash_size`; `app_partition_size` (partizione app in esecuzione); `app_image_size`; `reset_reason`.
- `ModemHealth`: `supply` + `supply_mv` (ultimo `+CBC` valido), `temperature` + `temperature_c` (ultimo `+CPMUTEMP` valido). L'`Observation` dice quando è stato osservato/tentato e se è invalidato (QCRDY/reset modem); un errore non cancella l'ultimo valore valido.
- Costo: ~150–250 B per parte (ripetuto in ogni parte dell'epoch; il planner lo include nel budget).

### 1.4 `radio_diagnostics.proto`

`RadioDiagnosticsEnvelope` e topic `diagnostics/radio`: binding generati e API `MqttPublisher::radio()` esistono, ma **nessun chiamante** nel firmware [C].

## 2. Strutture runtime principali

| Struttura | File | Capacità / dimensione | Memoria | Politica |
|---|---|---|---|---|
| `CanRawStore` | `include/can_raw_store.h` | 2304 slot, 8192 bucket | DRAM statica | keep existing, HLL per i rifiutati |
| `CanSnapshotBatcher` (snapshot copia) | `include/telemetry_can.h` | 2304 frame | static in loop | 1 epoch alla volta |
| `ObservationQueue` | `include/driving_acquisition.h` | 256 | DRAM statica | DROP NEWEST |
| `driving::Runtime` (v3) | `src/driving/runtime.cpp` | ≤ 512 KiB (`static_assert`) | PSRAM, allocato una volta | `Engine` + `Outbox` + pacchetto scratch nanopb |
| `driving::TickHistory` | `include/driving/tick_history.h` | 3000 tick (30 s a 100 Hz) | nel Runtime | ring; sorgente di picchi e traccia 20 Hz |
| `Engine` pending | `include/driving/engine.h` | 512 osservazioni (~150 ms di lag) | nel Runtime | overflow → applicata subito, contata |
| `SignalBank` miss ring | `include/driving/signal_bank.h` | 256 eventi di perdita | nel Runtime | `missedBetween` esatto per manovra |
| `Aggregator` manovre chiuse | `include/driving/aggregator.h` | 4 | nel Runtime | piena → `maneuvers_dropped` |
| `MqttPublisher` coda normale | `include/mqtt_publisher.h` | 200 voci, payload ≤ 4096 | metadati DRAM, payload PSRAM | DROP OLDEST |
| `MqttPublisher` coda driving | idem | 512 pkt / 512 KiB, payload ≤ 1100 | PSRAM (anche metadati) | riserva riepiloghi |
| `diagnostics::History` | `include/diagnostic_history.h` | ultimi 20 comandi AT | DRAM | ring |

## 3. Flussi di lettura/scrittura

- Scrittura CAN: `CanRx` → `CanRawStore::receive` + `driving::receive` (sotto spinlock brevi).
- Lettura CAN: loop → `CanRawStore::snapshot(CanRawSnapshot&)` (copia completa sotto lock) → batcher.
- Driving: `Driving` task unico consumer di `ObservationQueue`, unico owner del `Runtime` (Engine, Outbox); legge GNSS solo tramite `ModemManager::gnssSnapshot()` (copia).
- Code MQTT: producer (loop, Driving) `telemetry()/drivingEvent()`; consumer `ModemTask` `peek()` → `acknowledge()/failed()`.

## 4. Identificativi

| ID | Origine | Formato |
|---|---|---|
| `device_id` | MAC eFuse | `wc-xxxxxxxxxxxx` (`src/mqtt_config.cpp`) |
| `client_id` MQTT | device_id | `wavecar-wc-…` |
| `boot_id` | `esp_random()` ×2 | uint64, bit0 = 1 |
| id coda normale | contatore | uint64 crescente |
| id coda driving | contatore | uint64 con bit 63 = 1 (distingue le code in `acknowledge`) |

## 5. Migrazioni

Nessuna migrazione dati nel firmware. Evoluzione per **versioni di schema** additive e tag riservati.
