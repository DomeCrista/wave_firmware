# DEVELOPMENT GUIDELINES

> Convenzioni ricavate dal codice esistente, non preferenze generiche.

## 1. Build, test, flash

| Azione | Comando |
|---|---|
| Build firmware | `pio run -e esp32-s3-devkitc-1` |
| Build diagnostica INT isolata | `pio run -e can-int-diagnostic` |
| Flash / monitor | `pio run -t upload` / `pio device monitor` (115200) — **solo con autorizzazione esplicita dell'utente** (hardware sul veicolo) |
| Log su file | `pio run -t seriallog` → `logs/` |
| Suite host completa | `powershell -NoProfile -ExecutionPolicy Bypass -File test/run_host_tests.ps1` |
| Solo Driving / CAN / LED | `test/run_driving_tests.ps1`, `test/run_can_tests.ps1`, `test/run_status_led_tests.ps1` |
| Rigenera protobuf | `python tools/generate_nanopb.py` (serve un Python con `nanopb==0.4.9.1` e `protoc` nel PATH o `grpcio-tools`; verificare che i binding non toccati restino identici) |

Prerequisiti test: `g++` (C++11) e `python` nel PATH; i test LED richiedono NeoPixel già scaricato da una build PlatformIO
(`.pio/libdeps/...`); `test_loop_stack_budget.py` richiede la build firmware (`-fstack-usage`). Nessuna CI nel repo.

## 2. Naming e struttura

- File `snake_case.cpp/.h`; header in `include/`, implementazione in `src/`; un dominio con più moduli usa una sottocartella (`include/driving/`, `src/driving/`, compilata da PlatformIO senza filtri). Header-only per logica pura testabile (`modem_protocol.h`, `mobile_network_cache.h`, `driving_acquisition.h`, `driving/tick_history.h`).
- Non usare nomi che collidono con macro Arduino (`bit`, `min`, `max`, `abs`, `round`…) nel codice compilato anche per il firmware: il test host non le rileva.
- Classi `PascalCase` (`ModemManager`, `CanRawStore`); metodi `camelCase`; membri privati con suffisso `_` (`status_`, `lock_`).
- Namespace per dominio: `driving::`, `diagnostics::`, `can_int::`, `modem_protocol::`, `modem_config::`, `gnss_config::`, `board_pins::`, `app_log::`.
- Enum `enum class` con valori `snake_case` (modem/MQTT) o `PascalCase` (driving); costanti `constexpr` in namespace anonimi.
- Macro di configurazione `UPPER_SNAKE` con `#ifndef` default + `static_assert` di validità (es. `STATUS_LED_*`, `CAN_RAW_CAPACITY`).
- Commenti e log: misti italiano/inglese; i log recenti tendono all'inglese `chiave=valore` (es. `CAN-SCHED cycles=… wakes=…`). Mantenere il formato `chiave=valore` per i log parsabili.

## 3. Pattern da usare

1. **Owner unico per risorsa** (SPI→CanRx, UART→ModemTask, LED→StatusLed). Mai accedere a UART/SPI da un altro task: aggiungere un'operazione all'owner.
2. **Snapshot**: stato privato `status_` → `publish()` sotto `portMUX` → lettori via `snapshot()` per copia.
3. **Nessuna allocazione nei percorsi caldi**; buffer grandi `static` o in PSRAM (`heap_caps_malloc(..., MALLOC_CAP_SPIRAM)`); attenzione agli stack (loopTask 8192, CanRx 4096, ModemTask 6144: le strutture grandi vanno fuori stack, vedi commenti "off the stack").
4. **Code limitate con politica di drop esplicita e contatori** (mai crescita illimitata).
5. **Budget cooperativo** (`CooperativeTaskBudget`) nei loop lunghi; `vTaskDelay` ≥ 2 tick per garantire sospensione reale.
6. **Log rate-limited** (ogni 1/10/60 s) e mai da ISR o dal percorso RX: il task CAN salva i dati in `status`, il loop li stampa.
7. **Fail closed** su CAN: in dubbio, disabilitare; mai fallback a modi che trasmettono.
8. **Contratti wire additivi**: nuovi campi con nuovi tag, tag ritirati in `reserved`, versione/`configuration_hash` aggiornati; aggiornare backend contract docs.
9. **Testabilità host**: nuove dipendenze ESP-IDF vanno stubbate in `test/host` (o `can_host`), e il file va aggiunto al comando `g++` del runner pertinente.

## 4. Gestione errori

- Ritorni `bool` + contatori in snapshot + log `APP_LOG_WARNING/ERROR` rate-limited. Niente eccezioni, niente `abort` per errori di runtime.
- Init di ogni sottosistema **non fatale** per gli altri.
- `assert` solo per invarianti interne (code, stato DATA_READY).
- Errori MQTT non devono innescare recovery LTE; errori LTE invalidano MQTT.

## 5. Regole da non violare

- ❌ Nessuna trasmissione CAN, nessun modo NORMAL/LOOPBACK, nessun ampliamento dell'allowlist `writeRegister`/`clearBits` senza richiesta esplicita.
- ❌ Nessun SPI, log, allocazione o decodifica nella ISR `onCanInterrupt`.
- ❌ Nessun accesso UART fuori da `ModemTask`; nessun comando AT inserito tra TOPIC/PAYLOAD/PUB di un publish.
- ❌ Non rimuovere un messaggio dalla coda senza `+CMQTTPUB` finale positivo.
- ❌ Non riusare tag Protobuf riservati; non modificare a mano `lib/TelemetryProto/src`.
- ❌ Non cambiare soglie/tipi Driving senza aggiornare la documentazione (`docs/driving-v3/`, BUSINESS_LOGIC §3); `config_hash` cambia da solo, i campi aggiunti a `Config` vanno inclusi in `Config::hash()`. Il Drive Score resta fuori dal firmware.
- ❌ Nel task Driving niente temporanei grandi (`Maneuver{}`, `TracePlan{}`): usare istanze statiche o membri del Runtime; controllare i report `.su` dopo la build.
- ❌ Non modificare tabella partizioni (verificata da `test_driving_partitions.py`) né aggiungere persistenza flash senza decisione esplicita.
- ❌ Non flashare/erasare il dispositivo né scrivere nel repo backend `../wave_backend` senza autorizzazione.
- ❌ Non inserire credenziali/segreti nel codice o nei documenti.

## 6. Anti-pattern già evitati dal codice (non reintrodurli)

- Strutture grandi su stack di task (causa di panic loopTask, docs/can_int_gpio9_stack.md).
- Log del percorso RX dal task CanRx (la console può bloccare più a lungo della finestra RX hardware).
- Scrittura intera di CANINTF per pulire flag.
- Considerare `OK` di un comando asincrono come esito finale.
- Usare un fix GNSS storico per dichiarare GNSS valido.
- Riprendere una transazione AT interrotta da QCRDY.

## 7. Convenzioni Git (osservate)

- Branch per feature (`gnss`, `mqtt`, `led`, `mcp2515`, `drive-score`) → PR verso `main`.
- Messaggi commit brevi con prefisso `feat:` (spesso in italiano). Commit su `drive-score` marcati "do not merge"/"senza prova su hardware" indicano lavoro non validato.
- Prima di un commit: suite host verde, `git diff --check` pulito (prassi riportata nei rapporti in `docs/`).

## 8. Documentazione

