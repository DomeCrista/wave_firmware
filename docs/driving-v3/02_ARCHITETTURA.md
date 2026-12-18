# 02 — Architettura

> **Implementato** nel firmware (2026-11-04), testato su host, **non validato su HW**. Il codice è la fonte di verità: i riferimenti `file:riga` puntano a `src/driving/` e `include/driving/`.
> Restano invariati: MCP2515 LISTEN_ONLY, owner unici (SPI → `CanRx`, UART1 → `ModemTask`, LED → `StatusLed`), nessuna allocazione nel percorso RX, code limitate con contatori di drop.

## 1. Pipeline
```
MCP2515 ─ISR GPIO9─> CanRx (prio 3, owner SPI)            [invariato]
             │ Observation{acquired_us = esp_timer alla lettura SPI, id, data}  (solo 6 ID)
             ▼
      ObservationQueue (256, DROP NEWEST, contatori)       [invariato, allowlist ridotta]
             │ unico consumer, pop ogni 10 ms
             ▼
 Task Driving (prio 2, 8 KiB, vTaskDelayUntil 10 ms) ── Engine (C++ puro, testabile su host)
   ├─ pending 512      osservazioni in attesa: lag 150 ms + lookahead per ID
   ├─ SignalBank       frame → 10 canali, tempo per ID, derivate, qualità, perdite
   ├─ TickHistory      3000 TickSample (30 s a 100 Hz): picchi esatti e traccia 20 Hz
   ├─ Detector ×4      BRAKING, ACCELERATION, STEERING, JERK (stessa FSM, metrica diversa)
   └─ Aggregator       arbitro: componenti → manovra, picchi, flag, posizione/UTC
             │ manovra chiusa (coda di 4)
             ▼
   Outbox ── codec nanopb ── PacketSink (runtime: MqttPublisher coda driving PSRAM)
             └─ ack → flash LED blu (esistente)
 GNSS: ModemManager::gnssSnapshot() (copia sotto lock) tramite l'interfaccia Environment, all'apertura e alla chiusura.
```
Principio [C]: `Engine` non conosce FreeRTOS, MQTT né GNSS. `src/driving/runtime.cpp` è l'unica shell verso `ModemManager`, `CanRawStore` e FreeRTOS; GNSS e trasporto arrivano come interfacce (`Environment`, `PacketSink`) sostituite da fake nei test.

## 2. Moduli
| File | Responsabilità |
|---|---|
| `include/driving/types.h` | `Observation`, `Channel` (10), `Quality`, `ManeuverType`, `Severity`, `QualityFlag`, `TickSample`, `Position`, `Component`, `Peaks`, `Maneuver`, `Environment` |
| `include/driving/config.h`, `src/driving/config.cpp` | `Config`, `defaults()`, `valid()`, `hash()` (FNV-1a in ordine canonico) |
| `include/driving/signal_bank.h`, `src/driving/signal_bank.cpp` | tabella di decodifica (10 righe del profilo v2 validato), tempo per ID (§3), filtri, derivate, qualità, ring delle perdite |
| `include/driving/detector.h`, `src/driving/detector.cpp` | FSM componente e metrica/gate/conferma dei 4 tipi |
| `include/driving/tick_history.h` | ring di `TickSample` (header-only) |
| `include/driving/aggregator.h`, `src/driving/aggregator.cpp` | arbitro (doc 1 §4), picchi (doc 1 §5), flag (doc 1 §6) |
| `include/driving/engine.h`, `src/driving/engine.cpp` | pending, lookahead, ordine del tick (§4) |
| `include/driving/codec.h`, `src/driving/codec.cpp` | pianificazione chunk, encode Summary/TraceChunk/Health |
| `include/driving/outbox.h`, `src/driving/outbox.cpp` | politica di invio (§6) su `PacketSink` |
| `include/driving/runtime.h`, `src/driving/runtime.cpp` | `driving::begin(boot_id)`, task, GNSS, MQTT, Health, log `DRIVE` |

Namespace C++ `driving`; "v3" compare solo nel contratto wire (`package driving_v3`, `schema_version = detector_version = 3`). Il percorso RX resta `driving::receive(Observation)` di [driving_acquisition.h](../../include/driving_acquisition.h), unico contatto con `CanRx`. Le sottocartelle sono compilate da PlatformIO senza filtri [C].

## 3. Tempo e derivate (correzione del difetto v2)
Fatto [C]: `Observation.time_us` è `esp_timer_get_time()` alla lettura SPI in `CanRx` ([mcp2515_spi_test.cpp:439](../../src/mcp2515_spi_test.cpp#L439)), quindi è **sempre in ritardo** rispetto all'arrivo sul bus. Normalmente il ritardo è di pochi ms (`ready_max_us` ≈ 4,6 ms nel log del 2026-11-04). Se però `CanRx` resta in stallo per almeno un periodo, un frame viene letto insieme al successivo dello stesso ID. In v2, `Δvalore/dt` su questi intervalli produceva falsi `Discontinuous`/`Gap`.

Regola v3 ([signal_bank.cpp](../../src/driving/signal_bank.cpp), `SignalBank::apply`) [C]:
1. **Periodo per ID** `P` = mediana degli ultimi 16 intervalli acquisiti. Resiste a burst e perdite sporadici, non si aggancia a un sottomultiplo, e dopo 5 frame non dipende più dal valore nominale (20 ms).
   - Scartate perché fallite nei test: la media mobile (falsata dalle perdite: 1 su 7 dà +17 %) e l'intervallo diviso per `n` (si aggancia ai sottomultipli).
2. **Lookahead**: se il frame successivo dello stesso ID ancora in attesa nell'`Engine` è letto meno di `P/2` dopo (evidenza di burst), il tempo effettivo è `e = min(acquisito, successivo_j − (j+1)·P)`, con fino a 4 frame successivi; altrimenti `e = acquisito`. Senza evidenza di burst la correzione non si applica. Questo evita il circolo vizioso, trovato nei test, in cui un `P` sovrastimato anticipava troppo i tempi.
3. **`dt = n·P`**, con `n = max(1, round((e − e_prec)/P))`:
   - `n > 1` vuol dire `n−1` frame persi: va nel contatore del canale e nel ring delle perdite (§5);
   - `n > stale_periods` (3) vuol dire un buco: derivata e filtro si riavviano.
4. **Filtro**: passa-basso del primo ordine `α = dt/(τ+dt)` sul valore, poi derivata del valore filtrato.

L'ISR non va modificata.

## 4. Ordine deterministico del tick (niente race condition)
Tutto lo stato Driving appartiene al solo task Driving. A ogni ciclo di 10 ms ([runtime.cpp:158](../../src/driving/runtime.cpp#L158)):
1. Svuota `ObservationQueue` (al massimo 256 elementi) in `Engine::observe`. La coda pending ha 512 posti; se è piena, la più vecchia viene applicata subito e conteggiata in `pending_overflows`.
2. `Engine::advance(now)` elabora i tick con `tick ≤ now − process_lag_ms` (150 ms), al massimo 200 per ciclo. Se resta indietro conta `tick_backlogs` e recupera ai cicli successivi, così lo storico resta contiguo.
3. Per ogni tick ([engine.cpp:59](../../src/driving/engine.cpp#L59)):
   1. applica le osservazioni con `acquired ≤ tick` (con lookahead);
   2. `SignalBank::sample` produce il `TickSample`, che va in `TickHistory`;
   3. i 4 detector girano in ordine enum;
   4. `Aggregator::step` (qualifiche, poi picchi e fine componenti, poi chiusura).
4. Le manovre chiuse si leggono con `popClosed` e si inviano subito (§6).
5. Bus silenzioso: i tick avanzano comunque. I canali diventano `Stale` (età > 3·P) e le componenti attive finiscono con `signal_gap`. Al ritorno dei frame il buco per ID riavvia le derivate. Non esiste una "sessione": `maneuver_id` è monotono per boot.

## 5. Memoria (misurata dalla build)
| Struttura | Dimensione | Posizione |
|---|---|---|
| `TickHistory` 3000 × `TickSample` (~72 B) | ~216 KiB | Runtime |
| pending 512 × `Observation` (32 B) | 16 KiB | Runtime |
| `SignalBank` (10 canali, 6 ID con finestra di 16 intervalli, ring di 256 perdite) | ~6 KiB | Runtime |
| `Aggregator` (manovra aperta, 4 chiuse) | ~3 KiB | Runtime |
| `Outbox`: `driving_v3_DrivingPacket` scratch (~7,3 KiB), buffer di 1100 B, `TracePlan` | ~9 KiB | Runtime |
| **Runtime** | `static_assert ≤ 512 KiB` | PSRAM, allocato una volta in `begin()` |

Il v2 occupava circa 3,7 MiB. Stack del task: 8 KiB. Il frame più grande è 352 B (`loop`, report `-fstack-usage`) [C]. I temporanei grandi (`Maneuver{}`, `TracePlan{}`, `HealthData{}`) sono stati sostituiti da istanze statiche costanti.

## 6. Invio a chiusura e capacità di trasporto
`Outbox::sendManeuver` ([outbox.cpp:6](../../src/driving/outbox.cpp#L6)) [C]:
1. `planTrace` decide i confini dei chunk misurando con `pb_get_encoded_size` contro **l'intestazione peggiore**: `device_id` di 15 caratteri, `sequence`, `boot_id` e `config_hash` ai varint massimi (gli ultimi due erano a 0 fino al 2026-11-05: un chunk al limite poteva superare 1100 B in produzione). Il test ha scoperto che con `device_id` vuoto i chunk reali superavano i 1100 B.
2. `PacketSink::admits(1 + n_chunk, byte)` usa `MqttPublisher::drivingAdmits` (limiti senza la riserva dei riepiloghi).
3. Se c'è spazio: riepilogo come *summary*, poi chunk 0..n−1 come evidenza. Se non c'è: solo riepilogo con `TRACE_DROPPED` e `trace_chunk_count = 0`. Se nemmeno il riepilogo viene accettato: `maneuvers_dropped`.
4. Un riepilogo successivo può sfrattare dalla coda i chunk di una manovra precedente (politica esistente della coda driving). Il backend vede chunk mancanti.

Health ogni 60 s come *summary*; se non viene ammesso riprova dopo 1 s. Nella coda MQTT l'arbitraggio esistente fa passare 2 pacchetti driving per ogni messaggio di telemetria ([mqtt_publisher.cpp:149](../../src/mqtt_publisher.cpp#L149)).

**Capacità del modem** [C dal log del 2026-11-04]:
- Ogni publish costa circa 100 ms fissi più circa 0,1 ms per byte.
- Una manovra tipica (riepilogo + 2 chunk) impegna il modem per circa 0,4-0,5 s.
- Con la telemetria a 2 epoch/s il modem è già vicino alla saturazione (KNOWN_ISSUES A12, decisione D1 nel doc 4 §7).

## 7. Errori e degradi
| Condizione | Comportamento [C] |
|---|---|
| Allocazione PSRAM fallita | log `DRIVE` di errore; CAN, modem e telemetria continuano |
| `Config::valid()` falso | `Engine` disabilitato (nessuna manovra), Health con `config_invalid`, errore nel log al boot |
| Drop software di `ObservationQueue` | `QUEUE_LOSS` sulla manovra aperta; contatore in Health |
| Overflow del controller MCP2515 | nessun flag: i frame persi diventano `missed_samples` per canale (doc 1 §6); il totale va in Health |
| Pending pieno | osservazione più vecchia applicata in anticipo, `pending_overflows` |
| Task in ritardo | `tick_backlogs`; nessun tick saltato |
| Coda delle manovre chiuse piena (4) | `maneuvers_dropped` |
| GNSS assente o vecchio | `NO_POSITION` / `NO_UTC` |
| Encode fallito | `encode_failures` (i test sui casi peggiori lo escludono) |

## 8. Osservabilità
- Log `DRIVE` ogni 60 s ([runtime.cpp](../../src/driving/runtime.cpp), `logSummary`): rx, tick, manovre aperte/chiuse/inviate/perse, chunk, late, backlog, drop di coda, rifiuti per tipo, stack libero. Inoltre 6 righe `id=… frames period_us max_gap_us`, che servono a misurare i periodi reali.
- Log `DRIVE maneuver …` per ogni manovra inviata: tipo, severità, durata, componenti, flag, perdite, chunk.
- Health MQTT (doc 3) con gli stessi contatori, la qualità per canale e la configurazione completa.

## 9. Test (`test/driving_engine_test.cpp`, `test/run_driving_tests.ps1`)
Il simulatore genera frame CAN reali dei 6 ID (codifica inversa di `SignalBank::extract` sul layout DBC) a partire da un profilo fisico del veicolo.
- Copertura: decodifica e bit di stato; tempo (lookahead, mediana, perdite, salti, stale); casi C1-C7; finestra di fusione; principale e parità; perimetro di `SIGNAL_GAP`; `missed_samples` e `QUEUE_LOSS`; burst con stesso risultato; troncamento e overflow; lag; codec (round-trip della traccia, casi peggiori, traccia rumorosa); capacità dell'outbox; configurazione non valida.
- `DRIVING_TEST_DUMP=1` stampa le manovre prodotte dagli scenari principali (diagnostica).
- Limite noto: non esistono registrazioni CAN raw ad alta frequenza del veicolo. La taratura avviene sulla traccia v3 al primo giro (doc 4 §5 F5).
