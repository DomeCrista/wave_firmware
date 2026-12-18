# Driving Maneuvers v3 — specifica di riprogettazione

> Stato: **firmware implementato (F1-F4), testato su host, NON validato su veicolo**; backend da allineare. Driving v2 rimosso.
> Data: 2026-11-04 · branch `drive-score` (modifiche non ancora committate). Codice: `src/driving/`, `include/driving/`, `proto/driving_v3.proto`.
> Legenda: [C] confermato sul codice attuale · [D] decisione di progetto · [V] da verificare/misurare. In caso di differenze vale il codice.

## Obiettivo
Registrare a bordo le **manovre di guida pericolose o aggressive** e inviarle al backend **a manovra conclusa**, ciascuna con:
posizione approssimata, inizio/durata, tipo, severità, picchi delle forze e **traccia di cosa è successo** nell'intervallo.
Il firmware misura; il punteggio resta nel backend.

## Documenti
| # | Documento | Contenuto |
|---|---|---|
| 1 | [01_REQUISITI_E_LOGICA.md](01_REQUISITI_E_LOGICA.md) | casi reali → manovre, segnali, metriche, soglie configurabili, arbitro, qualità |
| 2 | [02_ARCHITETTURA.md](02_ARCHITETTURA.md) | pipeline, moduli, tempo, concorrenza, memoria, errori, test |
| 3 | [03_CONTRATTO_WIRE.md](03_CONTRATTO_WIRE.md) | nuovo protobuf `driving_v3`, topic, dimensioni, allineamento backend |
| 4 | [04_PIANO_PULIZIA_E_IMPLEMENTAZIONE.md](04_PIANO_PULIZIA_E_IMPLEMENTAZIONE.md) | cosa cancellare, cosa tenere, fasi, criteri di accettazione |

## Decisioni chiave (sintesi)
1. **4 tipi di manovra**: `BRAKING`, `ACCELERATION`, `STEERING`, `JERK` (strattone, causa irrilevante). Nient'altro in produzione. [D]
2. **Una manovra = un evento**: eventi sovrapposti o distanti < 1 s si fondono; uno è il principale, gli altri sono componenti. [D]
3. **Soglie in unità fisiche** (m/s², m/s³, °/s) con 3 fasce di severità, tutte in un'unica configurazione con hash inviato. [D]
4. **Invio solo a chiusura**: riepilogo (1 pacchetto) + traccia 20 Hz (N pacchetti). Nessun invio durante la manovra. [D]
5. **Qualità per manovra** calcolata solo sui segnali che la manovra usa; niente `Gap` globale. [D]
6. **Derivate su `dt = n·P`** con periodo mediano per ID e correzione dei burst tramite lookahead: elimina i falsi salti dovuti al timestamp preso al drain SPI (doc 2 §3). [C]
7. **Nuovo protobuf** (`proto/driving_v3.proto`, topic `driving/maneuvers`): il contratto v1 non è adatto (vedi doc 3 §1). [D]
8. **Nessuna modalità**: un solo comportamento. [D]

## Stato e prossimi passi (continuità tra sessioni)
| Fase | Stato | Note |
|---|---|---|
| F0 prerequisiti | parziale | rimozione v2 autorizzata ed eseguita; backup in `firmware_backups/2026-11-03_60a1f1d/`; registrazioni raw **non disponibili**; periodi CAN non misurati |
| F1 rimozione v2 | **fatto** | ricerche di verifica (doc 4 §4) vuote nel codice; documenti v2 in `docs/archive/driving-v2/` |
| F2 contratto | **fatto** | `proto/driving_v3.proto`, binding rigenerati (gli altri identici) |
| F3 motore | **fatto** | `test/driving_engine_test.cpp` verde |
| F4 integrazione | **fatto** | `src/driving/runtime.cpp`, `MqttPublisher::drivingAdmits`; build ESP32-S3 verde, frame di stack ≤ 352 B |
| Backend B1-B8 | **fatto**, verificato in Edge headless | `../wave_backend`, branch `driving-v3`: WI-122, GUI-035/036/037, ADR-0088/0089/0090. Test con pacchetti prodotti dall'encoder di questo firmware (HTTP end-to-end incluso). La GUI mostra solo manovre v3; il v2 del backend è **deprecato**. Non provato con dispositivo/broker reali |
| F5 veicolo | da fare | flash a cura dell'utente (backend già pronto: riavviarlo prima, schema DB 9 con backup); leggere `DRIVE id=… period_us` e Health, poi tarare le soglie |

Correzioni emerse dai test e già integrate nella specifica:
- Il periodo per ID è la **mediana** degli intervalli acquisiti, non una media mobile, che le perdite falsano.
- La **correzione con lookahead** si applica solo con evidenza di burst (frame successivo letto dopo meno di P/2).
- I chunk si dimensionano con il `device_id` più lungo.
- La chiusura attende le componenti `PENDING` iniziate dentro la finestra.
- `missed_samples` si conta sull'intervallo esatto [inizio, fine].
- Il nome `bit()` è stato vietato nel codice firmware, perché in Arduino è una macro.

Decisioni: D1 decisa (telemetria un epoch ogni 660 ms), aperte D2 (filtri hardware MCP2515), D3 (dimensione dei pacchetti): doc 4 §7.

## Prerequisiti (stato al 2026-11-04)
- **Rimozione di `proto/driving_events.proto` e dei binding: AUTORIZZATA dall'utente** (doc 4 §2). Backup del firmware precedente in `firmware_backups/2026-11-03_60a1f1d/`.
- **Scrittura nel backend `../wave_backend` per B1..B8: AUTORIZZATA**, solo dopo il firmware, su branch dedicato.
- **Registrazioni CAN raw: NON disponibili** (l'utente non può registrarle). I test usano tracce sintetiche; le soglie si tarano al primo giro con la traccia a 20 Hz del v3 stesso (doc 4 §5 F5).
- **Periodi nominali dei 6 ID: da misurare.** Il log del 2026-11-04 non li contiene (auto ferma, nessuna riga per ID). Il v3 parte da 20 ms e dopo 5 frame usa la mediana misurata; i periodi reali compaiono nel log `DRIVE id=…` e in Health (doc 2 §3).
- **Decisioni aperte** D1-D3 (doc 4 §7), in particolare telemetria a 2 epoch/s.
