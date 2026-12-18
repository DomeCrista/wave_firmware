# 04 — Piano di pulizia e di implementazione

> **Eseguito** per F1-F4 il 2026-11-04 (stato in [README](README.md)). Elenco file verificato con `git ls-files` [C].
> Differenza dal piano: in F1 sono stati cancellati anche `tools/check_driving_contract_parity.py` (dipendeva dagli enum v2) e i fixture `test/fixtures/driving/*`.
> Obiettivo: alla fine non deve restare **nessuna** riga di Driving v2 che possa essere compilata, eseguita o letta per errore.

## 1. Da cancellare (codice firmware)
| File | Motivo |
|---|---|
| `include/driving_analytics.h` | tipi v2: 35 segnali, 23 `EventType`, `Reason` con `Gap` globale, FSM, ring da ~3,7 MiB |
| `include/driving_event_codec.h`, `src/driving_event_codec.cpp` | codec del batch v1 |
| `src/driving_event_detector.cpp` | 23 FSM, `Configuration` v2, hash v2 |
| `src/driving_signal_processor.cpp` | derivate su `dt` misurato (causa dei falsi `Gap`), freshness v2 |
| `src/driving_runtime.cpp` | finestre, chunk di contesto e frame raw, sessioni, health v1 |
| `src/can_signal_decoder.cpp` | si cancella **dopo** aver portato nel nuovo `signal_bank.cpp` le sole 10 righe di `defs` usate (doc 1 §2) e la funzione `extract` già validata. Le altre 19 righe (temperature, carburante, boost, ruote, stabilità, ecc.) non si portano |

## 2. Da cancellare (contratto e binding) — **richiede autorizzazione esplicita**
| File | Condizione |
|---|---|
| `proto/driving_events.proto` | prima il backend deve avere la sua copia per lo storico (esiste già: `../wave_backend/proto/driving_events.proto` [C]) |
| `lib/TelemetryProto/src/driving_events.pb.c/.h` | si rimuovono insieme al `.proto`, rigenerando con `tools/generate_nanopb.py` |

Va chiesta conferma perché tocca la regola sui protobuf del progetto. Il wire v1 non viene modificato: il firmware smette solo di produrlo.

## 3. Da cancellare (test, strumenti, artefatti)
| Elemento | Azione |
|---|---|
| `test/driving_analytics_test.cpp`, `test/driving_runtime_test.cpp`, `test/driving_v2_fixture.cpp`, `test/driving_replay.cpp`, `test/test_driving_replay.py` | cancellare (testano solo v2) |
| `test/fixtures/driving/trips.csv`, `report.json` | cancellare: sono snapshot a ~1 Hz con attese v2 e non servono a v3 |
| `test/driving_host/` (cartella vuota, non tracciata) | cancellare |
| `test/run_driving_tests.ps1` | riscrivere: togliere le righe 6-13 e 18-21 (v2), **tenere** 14-17 (`driving_queue_test`, coda MQTT invariata) |
| `tools/prepare_driving_contract.py`, `tools/prepare_driving_v2_delivery.py`, `tools/apply_driving_v2_delivery.py` | cancellare: consegna v2 al backend (scrivono in `../wave_backend`) |
| `tools/check_driving_contract_parity.py` | sostituire con la parità su v3 (B8, doc 3) |
| `tools/make_driving_boot_fixture.py`, `tools/inspect_driving_trips.py` | cancellare: producono fixture v2 da export e DB backend |
| `.driving-v2-stage/` (locale, gitignored) | cancellare in locale; togliere la riga 9 di `.gitignore` |

## 4. Da tenere e adattare
| File | Modifica |
|---|---|
| `include/driving_acquisition.h` | tenere `ObservationQueue`, `IdHealth`, `receive()`; includere i nuovi `types.h` al posto di `driving_analytics.h`; ridurre l'allowlist `acquisitionId` (righe 59-65) ai 6 ID `0x208, 0x305, 0x348, 0x38D, 0x3CD, 0x56E`. `CanRawStore` e la telemetria v5 non dipendono da questa allowlist: `canRawStore().receive` riceve tutti i frame separatamente ([mcp2515_spi_test.cpp:452-453](../../src/mcp2515_spi_test.cpp#L452-L453)) [C] |
| `src/mcp2515_spi_test.cpp` | invariato, salvo l'include (riga 10). Costruzione `Observation` (righe 445-452) e log della coda (righe 898-901) restano |
| `src/main.cpp` | include alle righe 15-16; `driving::begin` alla riga 153 resta con la stessa firma |
| `include/mqtt_publisher.h` / `src/mqtt_publisher.cpp` | coda driving invariata; hook LED blu (righe 309-310) invariato; aggiungere solo la query di capacità libera (doc 2 §6) e il suo test in `driving_queue_test.cpp` |
| `include/cooperative_task_budget.h` | riusare |
| `test/test_driving_partitions.py` | tenere: verifica le partizioni di default, non la logica Driving |
| `docs/can_driving_load.md`, `docs/driving_can_sources.json` | tenere: carico CAN e provenienza dei segnali DBC restano validi |
| `docs/driving_analytics.md`, `docs/driving-v2-contract.md`, `docs/driving_backend_contract.md`, `docs/driving_validation.md` | spostare in `docs/archive/driving-v2/` con un'intestazione "SUPERATO da docs/driving-v3" (servono come storia del "perché") |

Verifica di completezza al termine della fase F1: queste ricerche non devono dare risultati fuori da `docs/archive/` e dalla nuova implementazione: `DrivingEventBatch`, `driving_events.pb`, `EventType::`, `DrivingSignalProcessor`, `DrivingEventDetector`, `ContextTruncated`, `Gap|`, `acquisition_session`, `DRIVING_FULL_EVIDENCE`, `DRIVING_CONTEXT_EVIDENCE_LIMIT`, `DRIVING_SOURCE_EVIDENCE_LIMIT`.

## 5. Fasi
| Fase | Contenuto | Criterio di uscita |
|---|---|---|
| **F0** prerequisiti | (a) contratto doc 3 confermato dal backend; (b) autorizzazione per §2; (c) misura dei periodi dei 6 ID e registrazione raw dei casi C1..C7 (vedi sotto) | i tre punti chiusi e scritti in `README.md` |
| **F1** rimozione | §1-§3; `main` non avvia Driving; documentazione di progetto aggiornata ("Driving assente") | `test/run_host_tests.ps1` e `pio run -e esp32-s3-devkitc-1` verdi; ricerche §4 vuote |
| **F2** contratto | `proto/driving_v3.proto`, generazione nanopb, `codec.cpp` + test | encode/decode corretti; caso peggiore ≤ 1100 B per ogni tipo di pacchetto |
| **F3** motore | `config`, `signal_bank`, `detector`, `aggregator`, `trace_ring`, `engine` solo su host + test | tutti i test §6 verdi; replay deterministico |
| **F4** integrazione | `runtime.cpp`, query capacità publisher, log `DRIVE` | build verde; stack budget ok; la prova al banco senza veicolo produce solo Health |
| **F5** veicolo | guida di prova C1..C7, taratura delle soglie, aggiornamento dei default | ogni caso produce la manovra attesa (doc 1 §1); nessuna manovra in 10 min di guida tranquilla [V soglia] |

Il backend (B1..B8, doc 3 §6) procede in parallelo a F2-F4 e deve essere attivo prima di F5.

**Registrazioni raw (F0c).** Il firmware non ha un'uscita raw ad alta frequenza, e non se ne aggiunge una in produzione [D]. Due opzioni:
1. **Consigliata**: adattatore USB-CAN esterno in sola ascolto sul bus del veicolo, con log dei 6 ID.
2. Build di debug temporanea, mai in produzione, che stampa i 6 ID su seriale USB. Va concordata, e non tocca la configurazione dell'MCP2515 (LISTEN_ONLY).

In entrambi i casi il formato di input per il replay host è CSV `acquired_us,can_id,dlc,data_hex`.

## 6. Test minimi richiesti
**SignalBank**
- Burst: frame a 5 µs di distanza producono le stesse derivate del caso a periodo esatto.
- Un frame perso dà `dt = 2P` con derivata corretta; un buco di oltre `3P` reinizializza la derivata.
- Un salto oltre il limite fisico viene scartato come `Implausible`; dopo 2 scarti consecutivi il segnale si riallinea.
- `Stale` dopo `3P`; `Invalid` su sentinella e su valore fuori range.

**Detector** (per ognuno dei 4 tipi)
- Sotto soglia non succede niente; un picco più breve della durata minima viene scartato.
- Senza conferma non c'è qualifica.
- L'isteresi impedisce aperture ripetute intorno alla soglia; `release_ms` è rispettato.
- Un gate non soddisfatto blocca l'avvio.

**Aggregator**
- Componenti sovrapposte formano 1 manovra.
- Un intervallo di 0,9 s le unisce; uno di 1,1 s produce 2 manovre.
- Il principale segue severità, poi priorità, poi picco normalizzato.
- `JERK` è principale solo se è l'unico tipo; la severità della manovra è il massimo delle componenti.
- La nona componente alza `COMPONENTS_OVERFLOW`; 20 s danno `TRUNCATED` più `continues_maneuver_id`.
- **Regressione v2**: un segnale non usato che diventa `Stale` non alza `SIGNAL_GAP`. Un segnale usato sì.
- Il caso C1 sintetico (accelerazione, cambio, accelerazione) produce 1 manovra.

**Codec**
- Ogni tipo di pacchetto nel caso peggiore resta ≤ 1100 B.
- Il round-trip della traccia dà delta → valori assoluti identici; `invalid_mask` vuota se tutto è valido.
- I chunk sono decodificabili singolarmente.

**Runtime e capacità**
- Con coda piena per la traccia: viene inviato solo il riepilogo con `TRACE_DROPPED`.
- Con coda piena anche per il riepilogo: `maneuvers_dropped` aumenta.
- L'ordine di invio è riepilogo, poi chunk 0..n-1.

**Replay**
- Le registrazioni F0c danno manovre golden stabili.
- Con i timestamp compressi a burst il risultato è identico.

## 6a. Test aggiuntivi dal log del 2026-11-04
- Perdita di singoli frame (`n = 2, 3`): derivata corretta e `missed_samples = n − 1`, nessun flag. Oltre `stale_periods`: `SIGNAL_GAP`.
- L'overflow del controller da solo non alza mai `QUEUE_LOSS`.
- Osservazioni con 110 ms di ritardo di elaborazione non producono `late_observations` con `process_lag_ms=150`.

## 7. Decisioni aperte
| # | Tema | Proposta |
|---|---|---|
| D1 | Telemetria a 2 epoch/s satura il modem (KNOWN_ISSUES A12) | **DECISA 2026-11-04**: un epoch ogni 660 ms. Verificare su HW `queue`/`queue_age_ms` con Driving attivo |
| D2 | Overflow MCP2515 (A5, nel log 755 eventi) | non toccare i filtri hardware ora: la telemetria v5 usa tutti i 77 ID e la regola del progetto vieta di ampliare l'allowlist `writeRegister` senza richiesta esplicita. Se dopo la prova il `missed_samples` fosse alto, valutare filtri hardware sui 12 ID |
| D3 | Pacchetti più grandi per ridurre l'overhead di ~100 ms | tenere 1100 B (limite anche dell'ingest backend); rivalutare dopo F5 con dati reali |

## 8. Documentazione di progetto da aggiornare durante l'implementazione
- **F1**: `MASTER_CONTEXT.md` (§3, §4, §7, §10), `ARCHITECTURE.md`, `BUSINESS_LOGIC.md` (sezione Driving), `DATA_MODEL.md` §1.2, `API_REFERENCE.md` (topic), `CODEBASE_MAP.md`, `KNOWN_ISSUES.md`. Le voci A2/A3 (HighLoad, StabilityIntervention) vengono chiuse come "rimosse".
- **F2-F4**: le stesse sezioni, descrivendo v3 come implementato solo dopo che i test sono verdi. I contenuti stabili di questa cartella si spostano nei documenti di progetto e qui resta lo storico delle decisioni.
- Ogni fase aggiunge una voce in `CHANGELOG.md`.
