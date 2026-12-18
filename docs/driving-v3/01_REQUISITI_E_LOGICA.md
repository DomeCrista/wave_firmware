# 01 — Requisiti e logica di rilevamento

> **Implementato** nel firmware (2026-11-04, `src/driving/`), testato su host, non validato su veicolo. Valori numerici = **punti di partenza [V]**, da tarare con guide reali (doc 4 §5 F5). In caso di differenze vale il codice.

## 1. Casi reali da registrare
| # | Situazione reale | Manovra attesa | Cosa deve emergere nel riepilogo |
|---|---|---|---|
| C1 | Partenza molto sportiva: tirate, accelerazioni violente, cambi repentini | `ACCELERATION` (eventuali `JERK` assorbiti) | partenza da fermo, giri max, n. cambi, intervallo min tra cambi, pedale max |
| C2 | Frenata brusca per pericolo (pedone, ostacolo) | `BRAKING` (± `STEERING`) | decel. max, pressione max, velocità inizio/fine, arresto sì/no |
| C3 | Inchiodata a un incrocio arrivando veloce | `BRAKING` | come C2, velocità iniziale alta |
| C4 | Inchiodata d'impulso a bassa velocità (distrazione) | `BRAKING` | decel. alta con velocità bassa; jerk di attacco alto |
| C5 | Schivata (buca/pericolo): sterzo rapido o piccoli scatti veloci, magari frenando | `STEERING` (± `BRAKING`) | velocità sterzo max, ampiezza, inversioni, forza laterale, frenata contemporanea |
| C6 | Curva presa all'ultimo | `STEERING` | velocità sterzo, jerk e accelerazione laterale max |
| C7 | Strattone di qualsiasi origine (buca presa, frizione, urto) | `JERK` | jerk max, durata breve; la causa non interessa |

Fuori ambito ora [D]: perdita di aderenza, velocità eccessiva, consumi, eventi "inefficienti", tutti i 23 tipi v2.

Per **ogni** manovra: posizione approssimata (inizio e fine), inizio, durata, tipo principale, severità, componenti, picchi, traccia dei segnali da 2 s prima dell'inizio a 1 s dopo la fine.

## 2. Segnali usati
Solo questi 10 segnali, da 6 CAN ID. Il mapping bit/scala è riusato dalla tabella validata v2 ed è ora in `definitions` di [signal_bank.cpp](../../src/driving/signal_bank.cpp) [C].

| Segnale | ID | Uso |
|---|---|---|
| `Speed` (km/h) | 0x38D | gate di velocità, `a_x = dv/dt`, traccia |
| `LongAccel` (m/s²) | 0x38D | `j_x = d(LongAccel)/dt`, traccia |
| `LatAccel` (m/s²) | 0x3CD | `j_y = d(LatAccel)/dt`, picchi, traccia |
| `Yaw` (°/s) | 0x3CD | traccia |
| `BrakePressure` (bar) | 0x3CD | conferma frenata, picchi, traccia |
| `BrakePedal` (bool) | 0x3CD | conferma frenata |
| `Steering` (°) | 0x305 | velocità sterzo `ω_s = dδ/dt`, ampiezza, inversioni, traccia |
| `Pedal` (%) | 0x56E | conferma accelerazione, picchi, traccia |
| `Rpm` | 0x208 | picchi, traccia |
| `Gear` | 0x348 | cambi marcia, traccia |

Grandezze derivate (calcolate nel modulo segnali, doc 2 §3):
- `a_x` = derivata filtrata di `Speed` (m/s²). Scelta [D]: non risente della pendenza, che altera `LongAccel` di ≈1 m/s² ogni 10% di pendenza. Da confermare contro `LongAccel` sui dati [V].
- `j_x`, `j_y` = derivate filtrate di `LongAccel` e `LatAccel` (m/s³). Si deriva il sensore, non `dv/dt`, per evitare una seconda derivata.
- `j` = √(j_x² + j_y²).
- `ω_s` = derivata filtrata di `Steering` (°/s, valore assoluto).

## 3. Le 4 manovre: metriche e soglie (configurabili)
Ogni tipo ha **una metrica scalare ≥ 0**, un **gate** (condizioni necessarie) e una **conferma**.

| Tipo | Metrica | Gate | Conferma (entro la componente) | Ingresso = LIEVE | MEDIA | FORTE | Uscita | Durata min |
|---|---|---|---|---|---|---|---|---|
| `BRAKING` | `−a_x` | `Speed ≥ 5 km/h` all'inizio | `BrakePressure ≥ 5 bar` **o** `BrakePedal` | 3,0 m/s² | 4,0 | 5,5 | 1,8 | 200 ms |
| `ACCELERATION` | `+a_x` | — | `Pedal ≥ 20 %` | 2,0 m/s² | 3,0 | 4,0 | 1,2 | 300 ms |
| `STEERING` | `|j_y|` | `Speed ≥ 15 km/h` | `ω_s ≥ 60 °/s` | 10 m/s³ | 15 | 22 | 6 | 200 ms |
| `JERK` | `j` | `Speed ≥ 15 km/h` | — | 25 m/s³ | 35 | 50 | 15 | 150 ms |

> Ritarate il 2026-11-19 dopo i primi 14 viaggi (valori precedenti in [BUSINESS_LOGIC §3.2](../project-context/BUSINESS_LOGIC.md)); vale `src/driving/config.cpp`.

Perché `STEERING` usa la forza laterale (`j_y`) e non i gradi [D]: uno scatto di pochi gradi in autostrada genera molta forza, una sterzata ampia in parcheggio quasi nessuna. La metrica in forza **scala da sola con la velocità** e copre C5/C6 senza tabelle per fasce di velocità. La conferma su `ω_s` attribuisce la forza al conducente e non alla strada.

Equivalenze per il backend: 1 g = 9,81 m/s² (3,5 m/s² ≈ 0,36 g).

### 3.1 Macchina a stati di una componente (uguale per i 4 tipi)
```
IDLE --metrica ≥ ingresso e gate ok--> PENDING (start = questo tick)
PENDING --metrica < ingresso--> IDLE (scartata, contatore rejected)
PENDING --durata ≥ durata_min e conferma vista--> ACTIVE (qualificata)
ACTIVE --metrica < uscita per release_ms (50 ms)--> IDLE (end = ultimo tick ≥ uscita)
qualsiasi --segnale richiesto non Valid--> IDLE (componente chiusa con SIGNAL_GAP se era ACTIVE; scartata se PENDING)
```
- Isteresi ingresso/uscita: niente sfarfallio intorno alla soglia.
- Nessun cooldown: le ripetizioni ravvicinate le gestisce l'arbitro (§4).
- La severità della componente è la fascia raggiunta dal **picco** della metrica.
- La conferma deve comparire almeno una volta tra `start` e la qualificazione; altrimenti la componente resta `PENDING` fino a scadere.

## 4. Arbitro: da componenti a manovra
L'arbitro è **uno solo** e gira nello stesso task, in ordine deterministico (doc 2 §4). Non serve nessun lock.

1. **Apertura**: la prima componente qualificata apre una manovra. `start` è lo `start` della componente, non l'istante della qualifica.
2. **Unione**: ogni componente che si qualifica mentre la manovra è aperta ne entra a far parte. Vale anche se è dello stesso tipo, per esempio una doppia frenata.
3. **Chiusura**: quando non c'è nessuna componente `ACTIVE` da `merge_gap` (1 s) **e** nessuna componente `PENDING` è iniziata entro quella finestra. Una `PENDING` iniziata entro 1 s tiene aperta la manovra finché si qualifica (ed entra) o viene scartata: una pausa più corta di `merge_gap` non divide mai una manovra. Le `PENDING` iniziate dopo la finestra non contano.
4. **Durata massima** di 20 s: la manovra viene chiusa con `TRUNCATED`. Se c'è ancora una componente attiva, se ne apre subito un'altra con `continues_maneuver_id` uguale all'id della precedente.
5. **Tipo principale**:
   - Si sceglie tra le componenti diverse da `JERK` quella con severità massima.
   - A parità di severità vale la priorità `BRAKING > STEERING > ACCELERATION`.
   - A parità anche di priorità vince il picco normalizzato più alto (picco/ingresso).
   - `JERK` è principale **solo se la manovra contiene unicamente componenti `JERK`**.
6. **Severità della manovra**: il massimo fra le severità di tutte le componenti, `JERK` compreso.
7. **Componenti**: al massimo 8 per manovra, in ordine di inizio. Oltre l'ottava: flag `COMPONENTS_OVERFLOW`, ma i picchi (§5) restano esatti.

Esempi attesi:
- **C1**: accelerazione, cambio marcia, accelerazione. Il calo di `a_x` durante il cambio dura meno di 1 s, quindi resta **una sola** manovra `ACCELERATION` con più componenti.
- **C5**: `STEERING` e `BRAKING` sovrapposte formano una manovra. Il principale è quella con severità più alta.
- **C7**: un solo `JERK` forma una manovra `JERK`.

## 5. Riepilogo calcolato sulla manovra
I valori sono calcolati a 100 Hz (tick) su tutta la finestra `[start, end]`, usando solo valori `Valid`. Sono esatti, non decimati.

| Campo | Definizione |
|---|---|
| `speed_start/end/max` | velocità a `start`, a `end` e massima |
| `came_to_stop` | `speed_end < 2 km/h` |
| `max_decel`, `max_accel` | massimo di `−a_x` e di `+a_x` |
| `max_lat_accel` | massimo di `|LatAccel|` |
| `max_long_jerk`, `max_lat_jerk` | massimo di `|j_x|` e di `|j_y|` |
| `max_steering_rate` | massimo di `ω_s` |
| `steering_amplitude` | `max(δ) − min(δ)` |
| `steering_reversals` | cambi di segno di `dδ/dt` con escursione ≥ 3° tra due inversioni |
| `max_brake_pressure`, `max_pedal`, `max_rpm` | massimi |
| `gear_start`, `gear_end`, `gear_changes`, `min_shift_interval_ms` | marce e cambi nella finestra; la marcia 0 (folle, mostrata anche durante il cambio) è ignorata, quindi 2 → 0 → 3 vale un cambio [V da verificare sul veicolo] |
| `launch` | `speed_start < 5 km/h` e principale `ACCELERATION` |

## 6. Qualità del dato
**Per segnale**, valutata a ogni tick:

| Stato | Regola |
|---|---|
| `Valid` | ultimo valore nel range fisico ed età ≤ `stale_periods × periodo misurato` (3×) |
| `Stale` | età oltre il limite |
| `Invalid` | sentinella o valore fuori range (dalla tabella `defs`) |
| *(salto non plausibile)* | non è uno stato: un salto oltre `max_rate·dt` scarta il campione (resta il valore precedente, che invecchia) e lo conta come perso (`implausible`, `missed`); al secondo scarto consecutivo il canale si riallinea al nuovo livello e riavvia la derivata |

**Per manovra** (`quality_flags`, bitmask):

| Bit | Flag | Quando |
|---|---|---|
| 1 | `SIGNAL_GAP` | un segnale **richiesto da una componente della manovra** non è stato `Valid` durante quella componente |
| 2 | `QUEUE_LOSS` | aumento dei drop **software** di `ObservationQueue` durante la manovra (perdita a raffica, su tutti gli ID) |
| 4 | `TRUNCATED` | manovra chiusa per durata massima |
| 8 | `TRACE_PARTIAL` | la traccia inizia dopo `start − pre`, per esempio subito dopo il boot |
| 16 | `TRACE_DROPPED` | traccia non inviata per mancanza di capacità di trasporto (doc 2 §6) |
| 32 | `NO_POSITION` | nessun fix GNSS fresco (età ≤ 3 s) all'apertura |
| 64 | `NO_UTC` | nessun riferimento UTC utilizzabile |
| 128 | `COMPONENTS_OVERFLOW` | più di 8 componenti |

Regola chiave [D]: un problema su un segnale che la manovra **non usa** non entra mai nei suoi flag. "Dati incompleti" per il backend significa `SIGNAL_GAP | QUEUE_LOSS`.

**Overflow del controller MCP2515** [C dal log del 2026-11-04]: `overflows=755` su `rx_total=718013` frame (≈ 0,1 %, circa 1 al secondo in media), con `EFLG=RX0OVR`. Il controller non dice quale ID è andato perso, quindi **non** può diventare un flag di manovra: sarebbe quasi sempre acceso. Si misura invece per segnale, nel punto in cui si vede: un frame perso dà un intervallo di ≥ 2 periodi sullo stesso ID. Il `SignalBank` conta questi **campioni mancanti** (`n − 1` per ogni intervallo di `n` periodi, con `n ≤ stale_periods`) e la manovra riporta in `missed_samples` il totale sui soli segnali che usa, nell'intervallo esatto [inizio, fine] (ring di 256 eventi di perdita con istante, `SignalBank::missedBetween`). Un buco di oltre `stale_periods` periodi resta `Stale`, quindi `SIGNAL_GAP`. Il backend pesa `missed_samples` rispetto alla durata. Gli overflow del controller compaiono solo in Health.

## 7. Posizione e tempo
- **Posizione d'inizio**: snapshot GNSS letto all'apertura della manovra. **Posizione di fine**: snapshot letto alla chiusura. Se il fix ha più di 3 s, la posizione è assente e si alza `NO_POSITION`. Precisione attesa: circa la distanza percorsa in 1 s (GNSS a 1 Hz), accettata come approssimazione.
- **Tempo**: `start_us` sull'orologio monotono di boot (sempre presente). `start_utc_ms` è ricavato dalla coppia di riferimento GNSS (UTC + uptime del fix) se il fix ha meno di 10 min; altrimenti è assente e si alza `NO_UTC`. Con `boot_id + start_us` il backend può comunque allineare la manovra alla telemetria v5.

## 8. Configurazione
Unica struttura `driving::Config` (doc 2 §2), valori di default a compilazione, tutte le grandezze in unità fisiche.

| Gruppo | Parametri (default) |
|---|---|
| Globali | `tick_ms=10`, `process_lag_ms=150`, `trace_period_ms=50`, `trace_pre_ms=2000`, `trace_post_ms=1000`, `merge_gap_ms=1000`, `max_maneuver_ms=20000`, `release_ms=50`, `stale_periods=3`, `position_max_age_ms=3000`, `utc_max_age_ms=600000`, `health_period_ms=60000`; `max_components=8` è una costante del contratto (non configurabile) |
| Per tipo | `entry`, `exit`, `medium`, `high`, `min_duration_ms`, `min_speed_kmh`, parametro di conferma (`brake_min_bar`, `pedal_min_pct`, `steering_rate_min_dps`) |
| Filtri | costante τ della derivata: `a_x` 50 ms, `j_x/j_y` 40 ms, `ω_s` 30 ms [V] |
| Per CAN ID | `nominal_period_us` = 20 ms per tutti: è solo la stima iniziale, sostituita dalla mediana misurata dopo 5 frame (doc 2 §3); `max_rate` per canale (velocità 90 km/h/s, accelerazioni 150 m/s³, sterzo 1800 °/s, freno 3000 bar/s, pedale 3000 %/s, rpm 20000/s) |

Invarianti verificati da `Config::valid()` e da `static_assert` sui default:
- `exit < entry < medium < high` e tutte le durate > 0;
- `trace_post_ms ≤ merge_gap_ms` (alla chiusura la coda della traccia è già nel ring);
- `trace_period_ms` multiplo di `tick_ms`;
- ring della traccia ≥ `pre + max_maneuver + merge_gap` più un margine.

Hash FNV-1a della configurazione serializzata in ordine canonico: viaggia in ogni pacchetto (`config_hash`). Il pacchetto Health contiene ogni volta la configurazione completa, così il backend conosce le soglie in vigore.
La modifica remota a runtime **non** fa parte di questa versione: si potrà aggiungere in seguito senza rompere il contratto (campo aggiuntivo).
