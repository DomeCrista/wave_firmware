# ARCHITECTURE

> Fonte di verità: il codice. Riferimenti `file:riga` validi a HEAD `fe4eb32`. Legenda [C]/[D]/[V] in [PROJECT_OVERVIEW.md](PROJECT_OVERVIEW.md).

## 1. Principi architetturali (confermati dal codice)

1. **Ownership esclusiva delle risorse hardware** [C]
   - SPI/MCP2515: dopo l'init solo il task `CanRx` (`src/mcp2515_spi_test.cpp:521`).
   - UART1/modem: solo `ModemTask` (`src/modem_manager.cpp:174`). MQTT e GNSS **non** toccano la UART: producono comandi che il manager invia.
   - NeoPixel: solo il task `StatusLed` (`src/status_led_driver.cpp:10`).
   - Wire/I2C: solo `setup()`/`loop()`.
2. **Comunicazione tra task via snapshot copiati sotto `portMUX` (spinlock brevi)** — mai lock lunghi, mai I/O sotto lock [C]. Pattern ricorrente: `status_` (privato, scritto dall'owner) → `publish()` copia in `published_` → `snapshot()` legge la copia.
3. **Acquisizione prima di tutto**: rete, encoding e analytics non devono mai bloccare la RX CAN (priorità, budget cooperativi, code limitate) [C].
4. **Memoria limitata e statica**: niente allocazioni nel percorso RX; strutture grandi `static` o in PSRAM; nessuna persistenza su flash [C].
5. **Passività CAN garantita a livello di driver**: allowlist di scritture registri, nessuna API TX, nessun modo NORMAL/LOOPBACK (`writeRegister`, `src/mcp2515_spi_test.cpp:320`) [C].
6. **Singleton** con `instance()` per i servizi (`ModemManager`, `StatusLedService`, `I2cDiagnostics`, `canRawStore()`, `driving::acquisition()`) [C].

## 2. Task FreeRTOS

| Task | Prio | Stack (byte) | Periodo | Creato in | Responsabilità |
|---|---|---|---|---|---|
| `CanRx` | 3 | 4096 | IRQ / poll 1 tick | `src/mcp2515_spi_test.cpp:682` | Drain RXB0/RXB1, store, coda driving |
| `Driving` | 2 | 8192 | 10 ms (`vTaskDelayUntil`) | `src/driving/runtime.cpp:188` | Driving v3: segnali, 4 detector, arbitro, invio manovre e Health |
| `ModemTask` | 1 | 6144 | 20 ms | `src/modem_manager.cpp:41` | UART1, LTE FSM, MQTT, GNSS, CSQ/COPS |
| `loopTask` (Arduino) | 1 [D] | 8192 | 100 ms | framework | `tickMcp2515`, telemetria 1 Hz, I2C tick, log stack |
| `StatusLed` | 0 | 2048 | 10 ms | `src/status_led_driver.cpp:42` | Rendering LED |
| `Diagnostics` | 0 | 10240 | 100 ms | `src/main.cpp:153` | Riepilogo 60 s, incident snapshot |
| ESP timer `can-rx-recovery` | — | — | one-shot 250 µs | `src/mcp2515_spi_test.cpp:688` | Risveglio `CanRx` se IRQ inaffidabile |
| ISR `onCanInterrupt` | — | — | fronte di discesa INT | `src/mcp2515_spi_test.cpp:122` | Maschera GPIO, notifica `CanRx` |

Task creati senza affinità di core (`xTaskCreate`) [C].

## 3. Sequenza di avvio (`setup()`, `src/main.cpp:126`)

1. `app_log::initialize()` → livelli per tag progetto.
2. Log PSRAM/heap; se PSRAM assente → LED errore.
3. `StatusLedService::begin()` (task LED).
4. `application_setup()` → costruisce `driving::acquisition()` e **`runMcp2515SpiTest()`**: reset, detection, test CNF1, bit timing, RXB config, LISTEN_ONLY, CANINTE=0x23, task `CanRx`, ISR. Fallimento = CAN disabilitato, app continua [C].
5. `mqtt().begin(mac)` → device_id `wc-<mac>`, topic.
6. `boot_id` casuale; `driving::begin(boot_id)` → `Runtime` in PSRAM + task `Driving` (fallimento non fatale).
7. `I2cDiagnostics::begin()`; `ModemManager::begin()` (code + `ModemTask`); task `Diagnostics`.

## 4. Flussi dati

### 4.1 RX CAN (percorso critico)

```mermaid
sequenceDiagram
  participant MCP as MCP2515
  participant ISR as onCanInterrupt
  participant RX as CanRx task
  participant ST as CanRawStore
  participant AQ as ObservationQueue
  MCP->>ISR: INT LOW (negedge GPIO9)
  ISR->>ISR: capture() probe, gpio_intr_disable
  ISR->>RX: vTaskNotifyGiveFromISR
  RX->>MCP: READ CANINTE/CANINTF/EFLG
  RX->>MCP: READ RX BUFFER 0 (0x90) / 1 (0x94)
  RX->>MCP: BIT MODIFY EFLG overflow / ERRIF
  RX->>AQ: driving::receive() (solo 6 ID)
  RX->>ST: receive() (ultimo frame per ID)
  RX->>RX: ricontrolla CANINTF; max 32 pass / 500 µs
  RX->>ISR: re-arm gpio_intr_enable se niente pendente
```

Dettagli [C]: `serviceRx` `src/mcp2515_spi_test.cpp:444`; verifica LISTEN_ONLY a ogni batch e ogni 8 pass; dopo un errore di stato
→ `failed()` = RESET del chip, CAN disabilitato **senza fallback NORMAL**. Budget di fairness `CooperativeTaskBudget(4000 µs, 32 turni)` →
`vTaskDelay(2)` forzato. Se l'IRQ risulta inaffidabile (wake senza flag o RX trovato in polling) si attiva un recovery a polling + timer 250 µs
solo con bus attivo (<100 ms dall'ultimo frame).

### 4.2 Telemetria v5 a 1 Hz (`application_process`, `src/main.cpp:52`)

1. Ogni 660 ms (`CAN_SNAPSHOT_INTERVAL_MS`, ~1,5 epoch/s) costruisce `TelemetryEnvelopeV5` statico: device/boot/uptime, rete (`captureNetwork`), GNSS (`captureGnss`), UTC derivato dal fix.
2. `CanSnapshotBatcher::begin` copia l'intero store (snapshot coerente), `plan()` calcola i confini delle parti con `pb_get_encoded_size` contro `payloadLimit() - 64` byte.
3. Per ogni parte: `capture()` imposta il callback nanopb, `sequence_number++`, `publisher().telemetry(...)` codifica **direttamente in un blocco PSRAM** e accoda (QoS0, topic `.../telemetry`).
4. Metadati LED (`can_valid`, `gnss_valid`) congelati per parte; il flash LED avviene solo quando **tutte** le parti dell'epoch sono confermate in ordine (`MqttPublisher::confirmed`).

### 4.3 Driving Maneuvers v3 (`src/driving/`)

Specifica completa: [docs/driving-v3/02_ARCHITETTURA.md](../driving-v3/02_ARCHITETTURA.md). Implementato e testato su host, **non validato su HW**.

```mermaid
flowchart TD
  AQ[ObservationQueue 256\nDROP NEWEST] -->|pop ogni 10 ms| PEND[Engine pending 512\nlag 150 ms]
  PEND -->|frame <= tick + lookahead stesso ID| SB[SignalBank\n10 canali, dt = n*P, qualità]
  SB -->|TickSample 100 Hz| HIST[TickHistory 3000 tick]
  SB --> DET[4 Detector\nBRAKING ACCELERATION STEERING JERK]
  DET -->|Qualified/Ended| AGG[Aggregator\narbitro, picchi, flag]
  HIST --> AGG
  AGG -->|manovra chiusa| OUT[Outbox\nriepilogo + chunk traccia 20 Hz]
  OUT --> EQ[coda driving PSRAM\n512 pkt / 512 KiB]
  HEALTH[Health ogni 60 s] --> EQ
```

- `Engine` (`src/driving/engine.cpp`) è C++ puro, senza FreeRTOS/MQTT/GNSS; il runtime (`src/driving/runtime.cpp`) è l'unico file che usa `ModemManager`, `CanRawStore` e FreeRTOS [C].
- Ordine del tick fisso (`Engine::runTick`, `src/driving/engine.cpp:59`): frame ≤ tick → `SignalBank::sample` → `TickHistory` → detector in ordine enum → `Aggregator::step`. Lo stato appartiene al solo task Driving: nessun lock [C].
- Tick elaborati fino a `now − process_lag_ms` (150 ms), al massimo 200 per ciclo; arretrati contati in `tick_backlogs` senza buchi nello storico [C].
- Invio alla chiusura (`Outbox::sendManeuver`, `src/driving/outbox.cpp:6`): pianificazione dei chunk, `drivingAdmits` per l'intera traccia, riepilogo come summary, poi chunk 0..n-1; senza spazio solo riepilogo con `TRACE_DROPPED` [C].
- Runtime in PSRAM `≤ 512 KiB` (`static_assert`); frame di stack massimo 352 B (`-fstack-usage`) [C].

### 4.4 Rete / MQTT (`ModemTask`)

Ciclo 20 ms: `receive()` (UART events + parsing righe) → timeout comando → `tick()` → `publish()` snapshot.
Ordine di precedenza in `tick()` (`src/modem_manager.cpp:1018`) [C]:
1. watchdog QCRDY, riconciliazione stato dati, `mqtt_service_.tick`, eventi backend;
2. finestra di quiete QCRDY → verifica controllata;
3. bootstrap AT (deadline 60 s);
4. se nessuna operazione di rete è dovuta: **MQTT** (`mqtt_service_.next`) → `AT+CSQ` ogni 10 s → `AT+COPS?` ogni 60 s → `AT+CBC` (prima di ogni publish, ripiego 5 s) / `AT+CPMUTEMP` (5 s) → GNSS;
5. altrimenti il passo LTE pianificato (`next_`).

Una sola transazione AT alla volta (`active_`). I prompt `>` del modem per payload binari sono gestiti in `receive()` scrivendo esattamente
`length` byte (`src/modem_manager.cpp:386`).

Code in uscita (`MqttPublisher::peek`, `src/mqtt_publisher.cpp:147`): alterna **fino a 2 pacchetti driving poi 1 normale** quando entrambe hanno dati.
Il pacchetto viene rimosso solo dopo il risultato finale `+CMQTTPUB: 0,0` (`acknowledge`).

### 4.5 LED

Produttori riportano fatti (`onNetworkState`, `onMqttState`, `notifyPublishSuccess`…); `StatusLedService::tick` decide il colore; il task LED scrive il pixel. Vedi [BUSINESS_LOGIC.md §6](BUSINESS_LOGIC.md).

## 5. Dipendenze interne tra moduli

```mermaid
flowchart LR
  main --> mcp2515_spi_test & telemetry_can & telemetry_gnss & modem_manager & driving_runtime & diagnostic_logger & i2c_diagnostics & status_led_service
  mcp2515_spi_test --> can_raw_store & driving_acquisition
  telemetry_can --> can_raw_store & mqtt_config
  driving_runtime --> driving_outbox & driving_acquisition & modem_manager & can_raw_store
  driving_outbox --> driving_codec --> driving_engine
  driving_engine --> driving_aggregator --> driving_detector & driving_signal_bank & driving_tick_history
  driving_signal_bank & driving_detector --> driving_config --> driving_types
  driving_acquisition --> driving_types
  modem_manager --> gnss_service & mqtt_service & mobile_network_cache & status_led_service & diagnostic_history & i2c_diagnostics
  mqtt_service --> mqtt_publisher --> status_led_service
  diagnostic_logger --> modem_manager & diagnostic_history
```

Nota [C]: in v3 solo `src/driving/runtime.cpp` accede a `ModemManager::instance()` (device_id, GNSS, publisher); il motore riceve GNSS e trasporto tramite le interfacce `Environment` e `PacketSink`, sostituite da fake nei test host.

## 6. Gestione errori

- **Nessuna eccezione**; errori come `bool` di ritorno + contatori diagnostici + log rate-limited [C].
- Fallimenti di inizializzazione **non fatali**: CAN, Driving (PSRAM), ModemTask, Diagnostics proseguono indipendenti; il LED va in ERROR solo per PSRAM assente, UART init fallita o task modem non creato [C].
- Modem: retry con backoff (`modem_protocol::backoff`: 15 s raddoppiato ogni 2 fallimenti, max 300 s), escalation COPS → CEER + CFUN=0/1 (cooldown 600 s) [C].
- MQTT: errori MQTT **non** innescano recovery LTE; backoff riconnessione 0/2/5/10/30 s [C].
- Incident (`diagnostics::requestIncident`): QCRDY, AT timeout, perdita rete, disconnessione MQTT, fallimenti MQTT ripetuti → snapshot stampato dal task Diagnostics [C].
- `assert` usati come invarianti (`MqttPublisher::assertInvariants`, `ModemManager::publish`) [C].

## 7. Stato e concorrenza

| Stato | Owner (scrittore) | Lettori | Meccanismo |
|---|---|---|---|
| `Mcp2515Status` | CanRx / init | loop, LED, Driving | `published_status` + `status_lock`, atomics ISR |
| `CanRawStore` | CanRx | loopTask (snapshot) | `portMUX` interno |
| `ObservationQueue` | CanRx (push) | Driving (pop) | `portMUX`, capacità 256 |
| `ModemSnapshot` / `MqttSnapshot` | ModemTask | tutti | `published_` + `lock_` |
| `GnssSnapshot`/`GnssMetrics` | ModemTask | loop, Driving, Diagnostics | `lock_` del servizio |
| Code MQTT | loop/Driving (push) | ModemTask (peek/ack) | `MqttPublisher::lock_` |
| `diagnostics::History` | ModemTask | Diagnostics | `portMUX` |

## 8. Autenticazione / autorizzazione

MQTT su TLS 1.2 verso `broker.example.com:8883` con username/password (utente broker `esp32`, ACL per-topic) [C]; credenziali in `include/mqtt_secrets.local.h` (git-ignored), CA ISRG Root X1 in `include/mqtt_ca.h`. Non ancora collaudato su HW [V]. Vedi [KNOWN_ISSUES.md](KNOWN_ISSUES.md).

## 9. Decisioni architetturali documentate

| Decisione | Motivo | Fonte |
|---|---|---|
| CAN solo LISTEN_ONLY, nessuna TX | Sicurezza sul veicolo | `src/mcp2515_spi_test.cpp:320`, docs/can_rx.md |
| Telemetria raw (nessuna decodifica DBC a bordo per v5) | Decodifica centralizzata nel backend | `proto/telemetry.proto` (campi 11/15 riservati), docs/can_v5_migration.md |
| Driving solo RAM/PSRAM, QoS0, niente journal flash | Partizione driving rimossa il 31/10/2026 | docs/archive/driving-v2/driving_validation.md |
| Driving v3: 4 manovre, arbitro unico nel task Driving, invio a chiusura, nuovo protobuf | v2 produceva eventi multipli per manovra e `Gap` globali | docs/driving-v3/README.md |
| Derivate su `dt = n·P` con periodo mediano per ID e lookahead | Timestamp preso al drain SPI, non all'arrivo sul bus | docs/driving-v3/02_ARCHITETTURA.md §3 |
| INT spostato da GPIO8 a GPIO9 | Interrupt storm su GPIO8 | docs/can_int_gpio9_stack.md, docs/gpio8_disconnected_diagnosis.md |
| Payload MQTT negoziato con `AT+CMQTTPAYLOAD=?` (max 4096) | Limite firmware modem | |
| Drive Score fuori dal firmware | Calcolo/calibrazione nel backend | docs/driving-v3/03_CONTRATTO_WIRE.md §6 |
| GNSS avviato solo con rete stabile da 1,5 s | Evitare QCRDY/conflitti AT | `include/gnss_service.h:6`, docs/gnss_service.md |
