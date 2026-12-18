# BUSINESS LOGIC

> Regole applicative e **perché** esistono. Legenda [C]/[D]/[V] in [PROJECT_OVERVIEW.md](PROJECT_OVERVIEW.md).
> Approfondimenti storici in `docs/*.md` (indicati per ogni sezione).

## 1. Acquisizione CAN passiva — `src/mcp2515_spi_test.cpp` (docs/can_rx.md, can_interrupt_storm.md, can_task_watchdog.md)

| Regola | Perché |
|---|---|
| Solo modo **LISTEN_ONLY**; `writeRegister` accetta solo CNF1-3, CANCTRL (config/listen-only), CANINTF=0, CANINTE ⊆ 0x23, RXB0CTRL=0x64, RXB1CTRL=0x60 [C] | Il dispositivo non deve mai trasmettere o fare ACK sul bus del veicolo |
| `BIT MODIFY` solo per EFLG overflow (0xC0) e CANINTF ERRIF (0x20) [C] | Scrivere CANINTF intero potrebbe cancellare un flag RX appena arrivato |
| Bit timing 8 MHz → 500 kbit/s: CNF1=0x00, CNF2=0x91, CNF3=0x01, sample point 75% [C] | Quarzo 8 MHz della scheda MCP2515 (non 16 MHz!) |
| Detection: dopo RESET CANSTAT/CANCTRL in Configuration, non tutti 0x00/0xFF, test toggle CNF1 ^0x55 con ripristino [C] | Evitare falsi positivi con bus SPI flottante |
| Perdita LISTEN_ONLY o stato impossibile → `failed()`: RESET, CAN disabilitato, **nessun fallback NORMAL** [C] | Fail closed |
| RXB0 letto prima di RXB1, rilettura CANINTF dopo RXB0 [C] | Preservare l'ordine dei frame in rollover (un payload vecchio non sovrascrive il nuovo) |
| `READ RX BUFFER` azzera il solo RXnIF; nessun clear esplicito successivo [C] | Un nuovo frame potrebbe già occupare il buffer |
| DLC 9..15 → 8; RTR senza payload; header con bit riservati → `read_errors` [C] | Classical CAN |
| ISR maschera il proprio GPIO, nessun SPI/log in ISR; re-arm solo con nessun flag pendente [C] | Interrupt storm osservati su GPIO8 |
| Overflow contati come "osservazioni di flag sticky", non frame persi [C] | RX0OVR/RX1OVR sono latch che coalescono più perdite |

**Store "ultimo frame per ID"** (`src/can_raw_store.cpp`) [C]: chiave = ID + flag extended; capacità 2304 slot, tabella hash 8192 a indirizzamento aperto.
A store pieno gli ID **già noti** continuano ad aggiornarsi, i nuovi vengono rifiutati e stimati con HyperLogLog a 256 registri (~6,5% errore). Perché: il backend riceve
ogni ID visto, con memoria fissa e senza allocazioni.

## 2. Telemetria v5 — `src/main.cpp`, `src/telemetry_can.cpp`

- Un **epoch ogni 660 ms** (~1,5/s), indipendente dalla connettività: le parti si accodano anche offline [C].
- Ogni parte ripete lo stesso contesto congelato (rete, GNSS, health); cambiano solo `sequence_number`, `part_index` e i frame [C].
- Partizionamento a byte: limite = `min(payloadLimit, 4096) - 64` di margine; se il solo contesto non entra → epoch scartato con warning [C].
- `payloadLimit` parte da **1203** byte (non verificato) e sale fino a 4096 dopo `AT+CMQTTPAYLOAD=?`; torna a 1203 dopo QCRDY [C].
- UTC = `fix_utc + (now - fix_uptime)` solo con fix valido; nessun orologio di sistema impostato [C].
- `can_valid` (LED) = MCP rilevato, sano, listen-only e almeno un frame non-RTR negli ultimi 3000 ms (`STATUS_LED_CAN_FRESH_MS`) [C].
- `gnss_valid` (LED) = GNSS ON, nessun no-fix consecutivo, posizione valida e non stale (≤ 5000 ms), coordinate nei range [C].

## 3. Driving Maneuvers v3 (specifica: [docs/driving-v3/01_REQUISITI_E_LOGICA.md](../driving-v3/01_REQUISITI_E_LOGICA.md))

Implementato in `src/driving/` e testato su host (`test/driving_engine_test.cpp`); **soglie riviste il 2026-11-05 sui dati del backend (vedi CHANGELOG), ancora non tarate su prove controllate; nessuna prova su veicolo** [C].
Driving v2 (23 eventi, `DrivingEventBatch`) è stato rimosso; storico in `docs/archive/driving-v2/`.

### 3.1 Ingresso e segnali
- In `ObservationQueue` entrano solo 6 ID (`include/driving_acquisition.h:61`): `0x208 0x305 0x348 0x38D 0x3CD 0x56E` [C]. `CanRawStore`/telemetria v5 ricevono comunque tutti i frame.
- 10 canali (`src/driving/signal_bank.cpp`, tabella `definitions`, bit/scala dal profilo validato `psa-d281a178`): Speed, LongAccel, LatAccel, Yaw, Steering, BrakePressure, Pedal, Rpm, Gear, BrakePedal [C].
- Derivate filtrate (passa-basso del primo ordine): `a_x = d(Speed)/dt` (τ 50 ms), `j_x`, `j_y` da LongAccel/LatAccel (τ 40 ms), velocità sterzo (τ 30 ms) [C].
- Tempo [C]: periodo per ID = mediana degli ultimi 16 intervalli acquisiti; se il frame successivo dello stesso ID è letto < P/2 dopo (burst), tempo effettivo = `successivo_j − (j+1)·P`; `dt = n·P`, `n = round(intervallo/P)`. `n > 1` → `n−1` campioni persi; `n > 3` → derivata riavviata.
- Qualità per canale: `Valid` / `Stale` (età > 3·P) / `Invalid` (sentinella, range, bit di stato). Salto oltre `max_rate·dt` → campione scartato e contato come perso; al secondo consecutivo si riallinea [C].

### 3.2 Manovre e soglie (`Config::defaults`, `src/driving/config.cpp:6`) [C]
| Tipo | Metrica | Gate (inizio) | Conferma | LOW/entry | MEDIUM | HIGH | Exit | Durata min |
|---|---|---|---|---|---|---|---|---|
| BRAKING | −a_x | v ≥ 5 km/h | freno ≥ 5 bar o pedale freno | 3,0 m/s² | 4,0 | 5,5 | 1,8 | 200 ms |
| ACCELERATION | +a_x | — | pedale ≥ 20 % | 2,0 m/s² | 3,0 | 4,0 | 1,2 | 300 ms |
| STEERING | \|j_y\| | v ≥ 15 km/h | \|sterzo\| ≥ 60 °/s | 10 m/s³ | 15 | 22 | 6 | 200 ms |
| JERK | √(j_x²+j_y²) | v ≥ 15 km/h | — | 25 m/s³ | 35 | 50 | 15 | 150 ms |

Soglie ritarate il 2026-11-19 sui primi 14 viaggi (1231 manovre: 80 % JERK, 76 % degli STEERING in HIGH con i valori precedenti; viaggi "calm" indistinguibili da "sporty"). Valori [V]: stima da simulazione sui picchi registrati, da verificare con un nuovo giro (manovre/min per `config_hash`). Valori precedenti: BRAKING 3,5/4,5/6,0/2,0; ACCELERATION 2,5/3,5/4,5/1,5; STEERING 4/7/10/2,5/100 ms; JERK 12/18/25/8/30 ms/5 km/h. τ invariati.

Macchina a stati unica (`src/driving/detector.cpp`): IDLE → PENDING (≥ entry e gate) → ACTIVE (durata min + conferma) → IDLE (sotto exit per 50 ms, oppure segnale richiesto perso → `signal_gap`).

### 3.3 Arbitro (`src/driving/aggregator.cpp`) [C]
- La prima componente qualificata apre la manovra; le successive vi entrano. Chiusura: nessuna componente attiva da 1 s **e** nessuna componente PENDING iniziata entro quella finestra.
- Durata max 20 s → `TRUNCATED` e nuova manovra con `continues_maneuver_id` se una componente è ancora attiva.
- Principale: severità massima tra le non-JERK, poi priorità BRAKING > STEERING > ACCELERATION, poi picco/entry; JERK principale solo se unico tipo. Severità manovra = massimo di tutte le componenti. Max 8 componenti (`COMPONENTS_OVERFLOW`).
- Picchi esatti a 100 Hz su [inizio, fine] da `TickHistory`; marcia 0 ignorata nei cambi; inversioni di sterzo con isteresi 3°.
- Flag di qualità: `SIGNAL_GAP` solo se perso un segnale richiesto **dalle componenti** della manovra; `QUEUE_LOSS` solo per drop software della coda; `missed_samples` = frame persi sui soli canali usati, in [inizio, fine]; `NO_POSITION` (fix > 3 s), `NO_UTC` (riferimento > 10 min).

### 3.4 Invio [C]
Alla chiusura (lag 150 ms): 1 `ManeuverSummary` (capacità riservata) + `TraceChunk` 20 Hz da 2 s prima a 1 s dopo (≤ 1100 B ciascuno). Se la coda non ha spazio per tutta la traccia: solo riepilogo con `TRACE_DROPPED`. Health ogni 60 s (retry 1 s) con contatori, qualità per canale, periodi misurati e configurazione completa. Contratto: [DATA_MODEL §1.2](DATA_MODEL.md).

## 4. Modem / rete LTE — `src/modem_manager.cpp` (docs/modem_manager.md, modem_robustness_review.md, modem_startup_review.md)

Sequenza normale [C]: `AT` (probing, deadline 60 s) → `AT+CMEE=2` → `AT+CFUN?` (se ≠1 → `CFUN=1`) → `AT+CPIN?` → `AT+CGDCONT?`
(scrive `1,"IP","internet"` se diverso) → `AT+CEREG=2` → `AT+CEREG?` fino a 1/5 → `AT+CGATT?` → `AT+NETOPEN?` →
`AT+CSOCKSETPN=1,1` (una volta) → `AT+NETOPEN` (max 4 tentativi) → **DATA_READY**. Health check ogni 600 s (CEREG/CGATT/NETOPEN).

| Regola | Perché |
|---|---|
| `online` solo se `isDataReadyInvariant()` (registrato 1/5 + attached + NETOPEN verificato) — asserito in `publish()` | MQTT e GNSS dipendono da un servizio dati reale |
| URC `QCRDY` → `MODEM_SETTLING`: invalidazione di tutto, quiete 2 s, poi verifica AT/CPIN/CEREG/CGATT/NETOPEN | Il modem si è resettato da solo; non riprendere transazioni interrotte |
| Escalation registrazione: COPS=0, poi CEER + CFUN=0 / attesa 4 s / CFUN=1 (cooldown radio 600 s) | Recupero progressivo senza martellare la radio |
| NETOPEN esaurito (4 tentativi) → `offline` con `data_open_exhausted`, `next_=none` | Stato terminale fino a QCRDY o riavvio [C/D] |
| GNSS e query CSQ/COPS/CBC/CPMUTEMP solo con rete stabile e senza publish in corso; CPMUTEMP ogni 5 s (`modem_config::health_poll_ms`) nello slot libero, **prima** del polling GNSS; `AT+CBC` **prima di ogni publish** (`MqttService::publishAboutToStart`, token `mqtt_publish_attempts`, mai dentro una transazione CMQTT) con il timer a 5 s come ripiego a MQTT fermo; la lettura entra nell'epoch successivo (lo snapshot è congelato alla creazione); non contano come azioni di rete né come fallimenti; range accettati 2000–6000 mV e −40..125 °C, altrimenti `INVALID_RESPONSE` | Non spezzare transazioni MQTT; ridurre QCRDY |

## 5. MQTT — `src/mqtt_service.cpp`, `src/mqtt_publisher.cpp` (docs/mqtt.md)

- **Telemetria CAN parziale** [C]: ogni epoch invia sempre i 26 ID in `include/can_telemetry_policy.h` (quelli che il backend usa); gli altri solo se il contenuto (`id`, `dlc`, flag, dati; non il timestamp) è cambiato dall'ultimo epoch **accodato con successo**. Snapshot completo: primo epoch del boot, dopo un enqueue fallito, quando la coda ha scartato/rifiutato messaggi, e ogni 40 epoch (~26 s). `CanSnapshotBatcher::commit()` registra lo stato inviato (hash FNV-1a per slot dello store). Misura su 3 viaggi reali: ~74 → ~32 frame/epoch (-56 % dei frame, circa -1 KB per epoch).
- Connessione: `ATE0`, pulizia sessione (DISC/REL/STOP, esiti ignorati), START, ACCQ, MQTT 3.1.1, `checkUTF8=0` (binario), optimeout 20 s,
  `CMQTTPAYLOAD=?`, LWT `status`="offline" QoS1, CONNECT keepalive 60 s clean session; dopo la connessione pubblica `online` retained QoS1 [C].
- Retain del LWT **non verificabile** con l'interfaccia AT documentata (logged warning) [C].
- Stabilizzazione 2 s dopo che la rete diventa pronta [C].
- Pubblicazione: TOPIC → PAYLOAD → PUB (timeout 60 s); intervallo minimo 100 ms tra publish [C].
- **Ack applicativo = risultato finale `+CMQTTPUB: 0,0`**: un semplice `OK` non rimuove il messaggio [C].
- Coda normale: 200 voci, payload in PSRAM, **DROP OLDEST** [C]. Coda driving: 512 pacchetti / 512 KiB PSRAM, riserva 32 pacchetti per i riepiloghi;
  un riepilogo può sfrattare evidenze ma mai un altro riepilogo o il pacchetto in volo [C].
- Prompt abortito (`TOPIC`/`PAYLOAD`/`WILLTOPIC`/`WILLMSG` chiuso senza terminale né byte inviati): il modem può essere in input, quindi a fine quarantena (2 s) riceve `X` × byte annunciati + CR, poi altri 500 ms di attesa. Il riempimento non viene pubblicato: la sessione fallita è sempre ricreata prima di un `CMQTTPUB`. Non si applica dopo `ERROR`, a input già scritto o dopo QCRDY/bootstrap [C].
- Byte fuori da 32-126 (esclusi tab/CR/LF) o riga oltre 511 caratteri: transazione chiusa con esito diagnostico `CORRUPTED`; per MQTT resta `mqtt_last_error=-1` come il timeout [C].
- Riconnessione: backoff 0/2/5/10/30 s; dopo 3 fallimenti incident `MQTT_REPEATED_FAILURE` [C].
- Nessun dato sopravvive a un reboot (nessuna persistenza) [C].

## 6. LED di stato — `src/status_led_service.cpp` (docs/status_led.md, led_status_v5.md)

| Stato | Colore | Condizione |
|---|---|---|
| BOOTING | blu fisso | avvio |
| WAITING_NETWORK / RECOVERING | giallo lampeggiante 0,6 s | rete non pronta / recovery / QCRDY |
| NETWORK_READY / MQTT_CONNECTING | ciano lampeggiante | rete pronta, MQTT non connesso |
| OPERATIONAL | verde fisso | rete + MQTT |
| ERROR o nessun publish da 30 s in OPERATIONAL | rosso lampeggiante 0,1 s | PSRAM assente, UART init, task modem |
| Overlay 120 ms dopo epoch v5 completo | bianco = CAN+GNSS ok · arancio = CAN ok, GNSS no · rosso = CAN non valido | solo in OPERATIONAL |
| Overlay 120 ms dopo publish confermato di un pacchetto Driving Events (`id` bit 63, `MqttPublisher::confirmed`) | blu; sostituisce un flash telemetria attivo | solo in OPERATIONAL |

## 7. GNSS — `src/gnss_service.cpp` (docs/gnss_service.md)

Polling 1 s con `AT+CGNSSINFO`; dopo ERROR ripetuti fallback `AT+CGPSINFO` per la sessione. Accensione `AT+CGNSSPWR=1` se OFF.
Backoff errori 1/2/5 s. Fix "stale" oltre 5 s. Velocità convertita da nodi a km/h. QCRDY sospende il servizio e dimentica lo stato di alimentazione [C].

## 8. Diagnostica

- Task Diagnostics: riepilogo ogni 60 s, snapshot su incident, warning stack < 2048 B [C].
- `tickMcp2515` (loop): riepiloghi CAN ogni 1 s nei primi 10 s, poi ogni 60 s (CAN-SCHED, CAN-IRQ, rx_hz, coda driving) [C].
- Log Driving ogni 60 s (tag `DRIVE`) [C].
