# PROJECT OVERVIEW — WaveCar firmware (`wave_firmware`)

> Ultima verifica sul codice: 2026-11-03, branch `drive-score`, HEAD `fe4eb32`.
> Legenda certezza usata in tutta la knowledge base:
> **[C]** confermato dal codice · **[D]** dedotto (coerente col codice, non esplicito) · **[V]** da verificare (hardware/backend/esterno).

## Cos'è

Firmware telematico per veicolo ("WaveCar") su **ESP32-S3** (scheda Waveshare ESP32-S3-SIM7670G-4G V2, PSRAM OPI) [C].
Ascolta in modo **passivo** il bus CAN del veicolo tramite un controller **MCP2515** (SPI, LISTEN_ONLY, 500 kbit/s),
legge posizione **GNSS** e stato rete dal modem **SIM7670G** (LTE), e pubblica tutto via **MQTT** (Protobuf binario)
verso un backend esterno [C]. Il veicolo di prova documentato è una **Peugeot 208** (profilo PSA) [C: `signal_profile="psa-d281a178-openleo-v1"`, docs/can_driving_load.md].

## Problema che risolve

1. Rendere disponibile al backend lo **stato completo del bus CAN** (ultimo frame per ogni ID, snapshot coerente a 1 Hz) senza decodifica a bordo [C].
2. Rilevare **manovre di guida** (frenata, accelerazione, sterzata, strattone) a bordo e inviarle a fine manovra con posizione, picchi e traccia 20 Hz, per un **Drive Score** calcolato dal backend [C; il punteggio NON è nel firmware, docs/driving-v3/README.md].
3. Funzionare con connettività LTE intermittente: code RAM/PSRAM limitate, mai blocchi dell'acquisizione per colpa della rete [C].

## Funzionalità principali

| Funzione | Stato | Dove |
|---|---|---|
| Acquisizione CAN passiva (ISR + task dedicato, nessuna TX possibile) | operativa [C], validata HW su GPIO9 [C: commit a90af65] | `src/mcp2515_spi_test.cpp` |
| Store "ultimo frame per ID" (2304 ID, hash, stima HLL degli ID rifiutati) | operativa [C] | `src/can_raw_store.cpp` |
| Telemetria v5 a 1 Hz partizionata per payload negoziato | operativa [C] | `src/main.cpp`, `src/telemetry_can.cpp` |
| Driving Maneuvers v3 (10 canali, 4 tipi, arbitro, riepilogo + traccia) | implementata e testata su host, **non validata su hardware**, backend da allineare [C] | `src/driving/`, `include/driving/` |
| Gestione modem LTE (state machine, recovery, QCRDY) | operativa [C] | `src/modem_manager.cpp` |
| MQTT via comandi AT `+CMQTT*` del modem | operativa [C] | `src/mqtt_service.cpp`, `src/mqtt_publisher.cpp` |
| GNSS (CGNSSINFO con fallback CGPSINFO, 1 Hz) | operativa [C] | `src/gnss_service.cpp` |
| Rete mobile (CSQ/COPS) nel payload | operativa [C] | `include/mobile_network_cache.h` |
| LED di stato NeoPixel | operativa [C] | `src/status_led_*.cpp` |
| Diagnostica I2C / batteria MAX17048 | **disabilitata** di default (`I2C_DIAG_ENABLED=false`), campo `battery` mai popolato [C] | `src/i2c_diagnostics.cpp` |

## Stack tecnologico

- **Linguaggio**: C++ (Arduino-ESP32 su ESP-IDF 4.4, FreeRTOS) [C]; test host compilati in **C++11** con `g++` [C].
- **Build**: PlatformIO, `platform = espressif32` (versione **non fissata**), board `esp32-s3-devkitc-1`, `qio_opi` [C]. Build documentata con Espressif32 7.1.3 [C: docs/mcp2515_first_boot_analysis.md].
- **Librerie**: Adafruit NeoPixel `^1.15.5` (lib_deps), **nanopb** 0.4.9.1 vendorizzato in `lib/nanopb` [C].
- **Serializzazione**: Protobuf proto3 (`proto/*.proto`) → binding nanopb generati e versionati in `lib/TelemetryProto/src` [C].
- **Trasporto**: MQTT 3.1.1 tramite stack interno del modem SIM7670G (nessuna libreria MQTT sull'ESP32) [C].
- **Tooling**: Python 3 (logger seriale, generazione nanopb, strumenti contratto/consegna), PowerShell (runner test) [C].
- **Backend** (fuori da questo repo): progetto fratello `../wave_backend` (Python, SQLite, GUI) [C: tools/*.py; contenuti V].

## Architettura ad alto livello

```mermaid
flowchart LR
  CAN[(Bus CAN veicolo)] -->|SPI 8MHz, INT GPIO9| RX[CanRx task\nprio 3]
  RX --> STORE[CanRawStore\nultimo frame per ID]
  RX -->|12 ID selezionati| Q[ObservationQueue 256]
  Q --> DRV[Driving task prio 2\nPSRAM < 512 KiB]
  STORE --> LOOP[loopTask\nsnapshot 1 Hz]
  LOOP -->|TelemetryEnvelopeV5| PUB[MqttPublisher\ncoda normale + coda driving]
  DRV -->|driving_v3.DrivingPacket| PUB
  PUB --> MODEM[ModemTask prio 1\nunico owner UART1]
  MODEM -->|AT +CMQTT*| LTE[(SIM7670G LTE)] --> BROKER[(broker MQTT)]
  MODEM -->|CGNSSINFO / CSQ / COPS| MODEM
```

Dettagli: [ARCHITECTURE.md](ARCHITECTURE.md).

## Stato attuale (sintesi)

Branch `drive-score` con Driving Maneuvers v3 (sostituisce v2) testato solo su host, non ancora provato su veicolo; analisi aperta di un mancato
rilevamento MCP2515 al primo boot ([KNOWN_ISSUES.md](KNOWN_ISSUES.md)). Dettagli: [PROJECT_STATUS.md](PROJECT_STATUS.md).

## Glossario

| Termine | Significato nel progetto |
|---|---|
| **v5 / TelemetryEnvelopeV5** | Messaggio telemetria corrente (`schema_version=5`): snapshot CAN completo + GNSS + rete. v3/v4 sono legacy. |
| **Snapshot / epoch / part** | Copia coerente del `CanRawStore` presa ogni 1000 ms (`snapshot_id`), divisa in `part_count` messaggi per rispettare il limite payload. |
| **boot_id** | 64 bit casuali (bit0 forzato a 1) generati a ogni avvio; identifica il boot lato backend. |
| **Manovra** | Unità inviata da Driving v3: componenti fuse dall'arbitro (frenata, accelerazione, sterzata, strattone) con tipo principale, severità e traccia. **Non** è un viaggio. |
| **Componente** | Superamento di soglia di un tipo (PENDING → ACTIVE → fine) dentro una manovra. |
| **Observation** | Frame CAN selezionato (uno dei 6 ID driving) con timestamp µs preso alla lettura SPI e sequenza. |
| **Sample** | Vettore dei 35 segnali decodificati con qualità (Valid/Candidate/Stale/…) a un istante. |
| **Candidate (qualità)** | Segnale decodificato da mapping non autorevole; non soddisfa i detector (`Sample::get` richiede `Valid`). |
| **Window / evidence** | Finestra pre/post evento (5 s + 5 s) con context sample e source frame grezzi inviati a chunk. |
| **Chunk traccia** | `TraceChunk` di una manovra: campioni 20 Hz delta-codificati, decodificabile da solo; il riepilogo dichiara quanti ce ne sono. |
| **Summary packet** | Pacchetto riepilogo protetto da riserva nella coda driving (può sfrattare evidenze). |
| **QCRDY** | URC emesso dal modem dopo un suo reset spontaneo; avvia lo stato `MODEM_SETTLING`. |
| **DATA_READY / online** | Stato modem con CEREG 1/5 + CGATT=1 + NETOPEN verificato. |
| **NETOPEN** | Apertura del servizio dati/socket del SIM7670G, prerequisito MQTT. |
| **LISTEN_ONLY** | Modo MCP2515 che non trasmette né fa ACK: garanzia di passività sul bus veicolo. |
| **Unbacked wake** | Risveglio da IRQ GPIO senza flag MCP2515 corrispondente (diagnostica "interrupt storm"). |
| **IDLE0 probe** | Hook idle sulla CPU0 usato solo per osservare starvation dello scheduler. |
| **DROP OLDEST / DROP NEWEST** | Politiche di overflow: coda MQTT normale scarta il più vecchio; `ObservationQueue` scarta il nuovo. |
