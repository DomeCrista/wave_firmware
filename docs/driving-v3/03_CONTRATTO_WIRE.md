# 03 — Contratto wire `driving_v3` e allineamento backend

> **Implementato nel firmware** (2026-11-04). Il backend deve implementare lo stream `driving_v3` (§6) prima della prova su veicolo.

## 1. Serve un nuovo protobuf? Sì [D]
Il contratto attuale `driving.DrivingEventBatch` ([proto/driving_events.proto](../../proto/driving_events.proto) [C]) non è adatto, per quattro motivi:
- **Tipi**: l'enum `EventType` ha 23 valori, con semantica diversa (`HARSH_*`, `MODERATE_*`, combinazioni come `BRAKING_CORNERING`). Riusarlo per 4 tipi diversi confonderebbe lo storico.
- **Struttura**: v1 trasmette un evento più contesto (`ContextSample` con fino a 35 `SignalValue` ciascuno, ~20 B per valore) e frame raw (`SourceFrame`). Non esiste il concetto di manovra con componenti, né di traccia a cadenza fissa.
- **Peso**: una traccia di 5 s a 20 Hz × 9 canali, codificata come `SignalValue`, occupa ~18 KB. Con array delta codificati occupa ~1,1 KB.
- **Semantica di qualità**: `reasons` di v1 include il `Gap` globale, che v3 elimina.

Aggiungere campi a v1 lascerebbe due semantiche nello stesso messaggio. Scelta: **nuovo file e package**, nuovo topic e nuovo stream nel backend. È additivo: v1 resta decodificabile nel backend per i dati storici.

## 2. Trasporto
| Voce | Valore |
|---|---|
| Topic | `wavecar/v1/devices/<device_id>/driving/maneuvers` (v1 usava `.../driving/events`) |
| QoS / retain | 0 / false (come la coda driving attuale [C]) |
| Payload massimo | 1100 B (`DrivingQueueLimits::payload_capacity` [C], uguale al limite di ingest backend `/ingest/driving` [C]) |
| Pacchetti per manovra | 1 `ManeuverSummary` + `trace_chunk_count` `TraceChunk` |
| Ordine di invio | prima il riepilogo, poi i chunk (0..n-1) |
| Health | 1 ogni 60 s |

## 3. Schema (`proto/driving_v3.proto`)
**Fonte di verità: [proto/driving_v3.proto](../../proto/driving_v3.proto)** (commentato campo per campo). Binding nanopb generati in `lib/TelemetryProto/src/driving_v3.pb.*` con `tools/generate_nanopb.py`; non modificarli a mano [C].

Struttura: `DrivingPacket { schema_version=3, device_id, boot_id (fixed64), packet_sequence, detector_version=3, config_hash (fixed32), oneof body { ManeuverSummary maneuver = 10 | TraceChunk trace = 11 | Health health = 12 } }`.

Differenze rispetto alla prima proposta di questo documento, introdotte durante l'implementazione (tutte additive rispetto alla proposta, nessun tag riusato):
- `Component.signal_gap = 8`: la componente è finita perché un segnale richiesto è andato perso.
- `ManeuverSummary.missed_samples = 17`: frame persi sui soli segnali usati, in [inizio, fine].
- `SignalHealth`: `missed = 5`, `period_us = 6` (periodo stimato dell'ID sorgente), `max_gap_us = 7`; contatori cumulativi dal boot.
- `Health.tick_backlogs = 6` (al posto di `tick_overruns`: nessun tick viene saltato); i contatori dopo `interval_ms` sono cumulativi.
- `DetectorConfig.process_lag_ms = 10`.

Unità della traccia (intere, delta per canale, primo campione del chunk assoluto): speed 0,1 km/h · long/lat_accel 0,01 m/s² · yaw 0,1 °/s · steering 0,1 ° · brake_pressure 0,1 bar · pedal 0,5 % · rpm 1 · gear 1. `invalid_mask` vuota significa tutti i campioni validi; altrimenti c'è una maschera per campione (bit = canale in ordine di tag 6..14) e il canale non valido ripete il valore precedente.

## 4. Dimensioni (verificate dai test, `test/driving_engine_test.cpp`)
| Pacchetto | Valore |
|---|---|
| `ManeuverSummary` (DrivingPacket) caso peggiore | ≤ 1100 B verificato; massimo teorico nanopb 538 B |
| `Health` caso peggiore | 707 B misurati, massimo teorico 758 B |
| `TraceChunk` | riempito dal codec fino a 1100 B misurati con l'intestazione peggiore (`device_id` di 15 caratteri); limite statico 120 campioni |
| Manovra tipica (2 s pre + ~2 s + 1 s post ≈ 100 campioni) | 1 riepilogo + 2 chunk (scenario frenata con sterzata nel test) |
| Traccia rumorosa/invalida (caso sfavorevole) | più chunk, tutti ≤ 1100 B (test `testNoisyTraceChunks`) |

## 5. Identità e deduplica
- Manovra: `(device_id, boot_id, maneuver_id)`. Chunk: la stessa chiave più `chunk_index`.
- `packet_sequence` permette al backend di rilevare i pacchetti persi per boot.
- Manovra completa = riepilogo + tutti i `chunk_count` chunk. Il backend mostra il riepilogo appena arriva e la traccia quando è completa; se manca qualche chunk, mostra gli intervalli mancanti.
- Ritrasmissioni: con QoS 0 non dovrebbero esserci duplicati, ma il backend li deve comunque trattare in modo idempotente sulla chiave.

## 6. Allineamento backend (`../wave_backend`, lavoro del backend, non scritto dal firmware)
Riferimenti attuali [C]: `backend/driving_contract.py` (verifica `schema_version == 1` e il topic `.../driving/events`), `backend/driving_storage.py` (stream `driving_v1`), `backend/driving_service.py`, `backend/driving_score_v2.py`, `backend/mqtt_adapter.py`, ingest `/ingest/driving`, API `/driving/...` (`type` 1..23).

| # | Attività backend | Note |
|---|---|---|
| B1 | Copiare `driving_v3.proto` e generare `driving_v3_pb2.py` | sorgente unica: il file firmware |
| B2 | Sottoscrizione `.../driving/maneuvers` e validazione (`schema_version == 3`, topic coerente con `device_id`) | v1 resta attivo per lo storico |
| B3 | Storage: tabella manovre (riepilogo e componenti) e tabella chunk; ricomposizione per chiave §5; stream `driving_v3` | idempotente |
| B4 | API: feed, dettaglio, live e replay per manovra; `type` 1..4; dettaglio con posizione e traccia ricostruita (delta → assoluto, unità §3) | gli endpoint v1 restano per lo storico |
| B5 | Health v3: salvataggio della configurazione in vigore per `config_hash` | spiega le soglie a ogni manovra |
| B6 | Score: nuova mappatura su 4 tipi × 3 severità più flag di qualità (ignorare o pesare meno `SIGNAL_GAP`/`QUEUE_LOSS`) | il calcolo resta nel backend |
| B7 | Frontend: marker sulla mappa a `start_position`, timeline della traccia, componenti evidenziate | |
| B8 | Strumento di parità enum firmware/backend su v3 | il vecchio `tools/check_driving_contract_parity.py` (v2) è stato rimosso dal firmware; il controllo v3 va scritto lato backend confrontando `proto/driving_v3.proto` |

Passaggio: il backend v3 entra in produzione **prima** del firmware v3. Il firmware v3 smette di pubblicare su `driving/events`. Non è previsto un periodo di doppio invio [D], perché raddoppierebbe il traffico senza vantaggi.
