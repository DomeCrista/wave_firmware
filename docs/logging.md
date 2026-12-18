# Logging e diagnostica RAM

In `platformio.ini` impostare un solo livello, poi ricompilare e caricare:

```ini
build_flags =
    -DAPP_LOG_LEVEL=0
    -DI2C_DIAG_ENABLED=true
```

| Valore | Livello | Contenuto |
| --- | --- | --- |
| 0 | NORMAL (default) | Startup, transizioni significative, rete pronta/persa, MQTT, eventi fix GNSS, warning/error, summary e incident. |
| 1 | DEBUG | NORMAL piu una riga conclusiva per ogni transazione AT. |
| 2 | TRACE | DEBUG piu TX/RX AT, parser e dettagli interni. |

Il precedente `APP_DEBUG_LOGS=0/1` resta un fallback per chi compila senza
`APP_LOG_LEVEL`. Il nuovo parametro ha precedenza. Non occorrono comandi runtime.
Le macro escluse non valutano gli argomenti. I tag sono APP, SYS, NET, MODEM, AT,
MQTT, GNSS, I2C e INCIDENT. MODEM riguarda UART/bootstrap/QCRDY; la rete usa NET.

## AT e history

DEBUG stampa, una volta al completamento:

```text
AT: id=123 cmd=CGNSSINFO result=SUCCESS duration=21ms qcrdy=0
AT: id=124 cmd=CMQTTPUB result=SUCCESS duration=27ms qcrdy=0 urc_result=0
AT: id=125 cmd=AT result=NOT_READY duration=10ms qcrdy=0
AT: id=126 cmd=CEREG result=TIMEOUT duration=5000ms qcrdy=0
```

TX/RX, terminali, vecchi dettagli SUCCESS e parser sono riservati a TRACE.
I payload MQTT trasmessi dopo il prompt non vengono loggati o salvati nella history.
La history contiene gli ultimi 20 comandi completati, in ordine cronologico:
id, nome breve (24 bytes, senza argomenti), esito, durata, uptime di completamento,
QCRDY e risultato URC quando presente. Storage fisso, senza allocazioni dinamiche.

I contatori AT sono cumulativi dal boot e conteggiano le transazioni completate.
SUCCESS/PARTIAL_SUCCESS incrementano success, NOT_READY incrementa not_ready, TIMEOUT incrementa timeout,
FAILED/INTERRUPTED incrementano failed; un completamento non incrementa piu categorie.
NOT_READY indica soltanto ERROR transitorio durante il probing iniziale AT, senza QCRDY/settling.
Non e un failure; la classificazione funzionale e i retry originali restano invariati.
Tutte le categorie del summary provengono dallo stesso snapshot history: timeout e
derivato da total-success-not_ready-failed, senza un secondo contatore incrementale.
Vale sempre total = success + not_ready + failed + timeout, anche se lo snapshot rete e
stato letto in un istante differente.
Un comando terminato per timeout con successo semantico parziale resta TIMEOUT
nella diagnostica AT; il risultato funzionale del modem resta invariato.
La durata usa la differenza unsigned a 32 bit, anche al wrap del clock.

## GNSS

Le transizioni interne FIXED/STALE e il normale polling non producono INFO.
La macchina GNSS e le soglie originali restano invariate e sono visibili in TRACE.
Il logging distingue dalla freshness:

- first fix: prima posizione acquisita;
- fix lost: prima risposta esplicita senza fix dopo una posizione, oppure lo stesso
  superamento della soglia frozen che gia generava il warning originale;
- fix recovered: ritorno di un fix fresco dopo una perdita osservata.

Un normale passaggio FIXED -> STALE -> FIXED non incrementa losses/recoveries.
Una sospensione del servizio per rete occupata/assente non viene considerata da sola
una perdita del fix. `gnss_valid_responses` conta risposte posizione parsate senza errori,
incluse le risposte valide senza fix. I contatori query/failure esistenti sono riusati.
Il TTFF diagnostico parte dalla disponibilita del servizio; il tempo di recupero parte
dalla perdita osservata. Questi timestamp non controllano nessuna azione del modem.

## Summary e incident

La task diagnostica (priorita 0, inferiore a ModemTask e loop applicativo) stampa un unico summary ogni 60 secondi, sostituendo il precedente
summary MQTT autonomo. Legge solo snapshot RAM di rete, MQTT, GNSS e I2C, history AT
e heap/PSRAM locali. Non esegue comandi AT, probe I2C o richieste verso il modem.

Gli hook nella task modem accodano solo la causa di un incident in una struttura fissa;
`diagnostics::Logger::logIncidentSnapshot()` legge cache/history e stampa dalla task
diagnostica. Al massimo un incident viene drenato per iterazione. Cause gia pendenti
sono accorpate; una perdita rete associata a un QCRDY gia pendente non genera un secondo
dump. L'eventuale overflow diagnostico ha un contatore separato e non influenza le FSM.

Trigger: primo QCRDY di ciascuna storm, timeout non-bootstrap di almeno 5000 ms fuori dalla storm, invalidazione di un
servizio dati precedentemente pronto, disconnect MQTT inatteso e terzo fallimento
MQTT consecutivo. Il criterio del terzo fallimento e soltanto diagnostico: backoff
e retry operativi sono quelli gia esistenti.

Snapshot e history fotografano la cache al momento della stampa, solitamente alla
successiva iterazione diagnostica (~100 ms); non costituiscono uno snapshot atomico di
tutti i componenti all'istante della URC. Il comando presente durante QCRDY e conservato
separatamente dalla history dei comandi completati. L'output console ha un costo finito,
ma i dump non vengono stampati dagli hook della ModemTask o dal producer applicativo e non usano UART1.
La task alloca 6144 bytes di stack soltanto allo startup; se non puo essere creata,
un errore SYS segnala che summary e dump non saranno disponibili.
Le metriche diagnostiche non modificano stati, soglie, timer operativi o payload protobuf.

## Esempi illustrativi

Boot normale (estratto):

```text
APP: Avvio; logging=NORMAL
SYS: PSRAM unavailable/disabled
MODEM: UART1 pronta: TX=18 RX=17, 115200 baud, 8N1
NET: OFFLINE -> BOOTING reason=initialization_progress duration=100ms
NET: OPEN_DATA -> DATA_READY reason=registered_attached_netopen_verified duration=1021ms
MQTT: network ready, stabilization 2000 ms
MQTT: stabilization complete, starting CMQTT flow
MQTT: ACQUIRING_CLIENT -> CONNECTING reason=session_progress duration=91ms
MQTT: CONNECTING -> CONNECTED reason=connect_result duration=1250ms
GNSS: GNSS power ON
GNSS: SEARCHING -> FIXED reason=first_fix ttff=4312ms lat=40.9610467 lon=16.9187483
```

Summary (le metriche sono cumulative, non delta dell'ultimo minuto):

```text
SYS: ===== 60s SUMMARY =====
SYS: uptime=60020 free_heap=218400 psram_total=0 psram_free=0 incident_queue_dropped=0
NET: state=DATA_READY cereg=1 cgatt=1 netopen=1 qcrdy=0 recoveries=0 last_qcrdy=never
MQTT: state=CONNECTED connected=1 queue=0 published=60 failed=0 dropped=0 reconnects=0 connect_attempts=1 connect_success=1 disconnects=0 last_error=0 reconnect_delay_ms=0 mqtt_publish_rate_hz=1.000 mqtt_last_publish_age_ms=120
GNSS: state=FIXED valid=1 age_ms=812 lat=40.9610467 lon=16.9187483 queries=25 valid_responses=25 failures=0 fix_losses=0 fix_recoveries=0
AT: total=221 success=216 not_ready=2 failed=3 timeout=0 avg_ms=22 max_ms=1250 total_duration_ms=4862
I2C: devices=1 errors=0 timeouts=0
SYS: =======================
```

Incident QCRDY durante uno startup con soli tre comandi gia completati:

```text
MODEM: QCRDY storm started count=1 total=1 last_at_before_qcrdy=AT+CGDCONT? time_since_last_at_ms=800 phase=NETWORK
INCIDENT: reason=QCRDY uptime=1800
NET: state=CONFIGURING CEREG=-1 CGATT=0 NETOPEN=0 qcrdy_total=1 recovery_count=0
MQTT: state=WAITING_NETWORK queue=2 GNSS: state=UNKNOWN fix_age_ms=0
AT: last_command=CGDCONT time_since_last_at_ms=1300 last_at_before_qcrdy=AT+CGDCONT?
AT HISTORY last=3
AT: id=1 cmd=AT result=SUCCESS duration=20ms timestamp_ms=120 qcrdy=0
AT: id=2 cmd=CMEE result=SUCCESS duration=10ms timestamp_ms=140 qcrdy=0
AT: id=3 cmd=CFUN result=SUCCESS duration=12ms timestamp_ms=172 qcrdy=0
```

Disconnect/reconnect MQTT (estratto, con dump history emesso dalla stessa funzione):

```text
MQTT: CONNECTED -> RECONNECT_WAIT reason=mqtt_failure duration=82000ms
MQTT: mqtt_last_error=26 mqtt_reconnect_delay_ms=0
INCIDENT: reason=MQTT_UNEXPECTED_DISCONNECT uptime=94120
NET: state=DATA_READY CEREG=1 CGATT=1 NETOPEN=1 qcrdy_total=0 recovery_count=0
MQTT: state=RECONNECT_WAIT queue=1 GNSS: state=FIXED fix_age_ms=512
AT: last_command=CMQTTPUB time_since_last_at_ms=212 last_at_before_qcrdy=n/a
AT HISTORY last=20
MQTT: RECONNECT_WAIT -> STARTING reason=session_progress duration=20ms
MQTT: STARTING -> STOPPING reason=session_progress duration=0ms
MQTT: STOPPING -> STARTING reason=session_progress duration=120ms
MQTT: STARTING -> ACQUIRING_CLIENT reason=session_progress duration=40ms
MQTT: ACQUIRING_CLIENT -> CONNECTING reason=session_progress duration=120ms
MQTT: CONNECTING -> CONNECTED reason=connect_result duration=800ms
```

Nel log reale il blocco history comprende tutte le entry disponibili, non solo l'intestazione.
Il prefisso standard ESP-IDF (severita, tempo, tag) e omesso negli esempi.

## Metriche aggiuntive e verifica PSRAM

I messaggi non ripetono il proprio tag: il prefisso del componente viene emesso
soltanto da ESP_LOG. Le etichette NET/MQTT/GNSS/AT all'interno di un dump INCIDENT
identificano invece sezioni diverse dal tag INCIDENT e restano utili.

`mqtt_publish_rate_hz` = delta dei publish completati con successo / secondi trascorsi
fra due summary, includendo status e radio. La prima finestra parte dal boot; le
successive partono dal summary precedente. Non e una media cumulativa e non usa
nuovi timer. Si usa il tempo realmente trascorso, anche se un summary viene ritardato.
`mqtt_last_publish_age_ms` deriva dal timestamp monotono dell'ultimo successo, mantenuto
come sola metadata diagnostica. Prima del primo publish vale `never`; resta disponibile
anche dopo un disconnect. Il timestamp e esteso a 64 bit oltre il wrap di millis().

NET stampa `last_qcrdy_age_ms` dal timestamp 64 bit gia esistente; prima del primo
QCRDY stampa `last_qcrdy=never`. Nessuna modifica alla recovery.

Verifica locale della build: `platformio.ini` seleziona `esp32-s3-devkitc-1` e non
imposta opzioni PSRAM dedicate. Il manifest installato descrive questa board come
ESP32-S3-DevKitC-1-N8 / No PSRAM. Il builder Arduino seleziona per default `qio_qspi`,
il cui SDK include `CONFIG_SPIRAM=1` e `CONFIG_SPIRAM_MODE_QUAD=1`. Quindi il supporto
SDK e presente, ma non e una configurazione verificata della PSRAM della scheda fisica.
Lo zero non dimostra assenza fisica del chip: puo indicare mancata rilevazione o
configurazione memoria incompatibile. Profilo, bus e impostazioni restano invariati.

API nella versione Arduino installata (`cores/esp32/Esp.cpp`):

- `ESP.getPsramSize()`: totale libero + allocato del heap `MALLOC_CAP_SPIRAM`;
- `ESP.getFreePsram()`: heap libero `MALLOC_CAP_SPIRAM`;
- entrambe restituiscono zero quando `psramFound()` e false.

Il summary espone `psram_total` e `psram_free`. Il setup stampa una sola volta
`SYS: PSRAM unavailable/disabled` se il totale e zero. Non vengono chiamati init,
probe o recovery della PSRAM; non viene cambiata alcuna configurazione hardware.

## Test

`powershell -ExecutionPolicy Bypass -File test/run_host_tests.ps1` comprende test
NORMAL/DEBUG/TRACE per gating degli argomenti, riga AT compatta, rollover della history,
contatori, ordinamento sotto concorrenza, cadenza summary e accorpamento incident.
Le suite modem/MQTT/GNSS/I2C verificano che readiness, retry e recovery restino invariati.

## QCRDY storm e quiet window globale

Qualsiasi QCRDY interrompe immediatamente la transazione corrente (history:
INTERRUPTED), invalida i dati di rete, sospende MQTT e query GNSS e porta a
MODEM_SETTLING, anche durante bootstrap, configurazione PDP e sequenze CFUN.
I terminali e gli URC tardivi non riconfermano il servizio durante questa attesa.

`QCRDY_QUIET_WINDOW_MS = 2000` si misura dall'ultimo QCRDY. Ogni QCRDY la
riavvia; CPIN READY e SMS DONE registrano solo attivita di reinizializzazione.
`QCRDY_SETTLING_TIMEOUT_MS = 15000` e esclusivamente un watchdog diagnostico:
ogni 15 secondi di episodio ancora aperto incrementa `qcrdy_settling_timeouts`
e stampa un warning compatto. Non permette mai di aggirare la quiet window.

Dopo il silenzio si verifica in sequenza AT, CPIN?, CEREG?, CGATT?, NETOPEN?.
Un nuovo QCRDY interrompe anche questa verifica e riavvia il settling. Una verifica
incompleta mantiene aperta la storm e viene ritentata dopo 2000 ms, sempre rispettando
il silenzio dall'ultimo QCRDY. Solo una sequenza completa di risposte valide chiude
l'episodio, anche se rete, attach o socket richiedono poi il normale ripristino.
MQTT riceve network_ready solo con registrazione, attach e NETOPEN verificati.

Il primo evento richiede un solo incident completo, i successivi stampano
`QCRDY storm update count=N`; al completamento viene emesso
`QCRDY storm settled count=N duration_ms=...`. Gli aggiornamenti restano nella
stessa storm anche se la task diagnostica ha gia drenato il primo incident.
Il summary riporta `qcrdy_storm_count`, `qcrdy_storm_start_ms`,
`qcrdy_storm_last_ms`, `qcrdy_storm_duration_ms`, `qcrdy_settling_timeouts`.
Start/last sono uptime monotoni a 64 bit; duration misura fino alla verifica
completata, poi resta congelata fino al prossimo episodio. `qcrdy_total` e cumulativo.
`last_at_before_qcrdy`, `time_since_last_at_ms` e `phase` descrivono il contesto
dell'ultimo evento osservato: non attribuiscono causalita al comando precedente.

Test host: `test/qcrdy_storm_test.cpp`, incluso in `test/run_host_tests.ps1`.

## Diagnostica backlog drain MQTT

Il passaggio a CONNECTED campiona atomicamente dimensione e ID della queue:
un nuovo drain parte solo con almeno 2 messaggi gia accodati. Con 0 o 1 messaggi
non parte alcun episodio. I normali publish live, anche se passano dalla queue,
non avviano drain. Il retained `online` non viene contato come messaggio drenato.

Gli ID iniziale/finale dello snapshot delimitano il backlog originale, senza
copiare payload o modificare queue, DROP OLDEST, scheduling, PSRAM o LED.
`mqtt_backlog_drain_initial_messages` resta congelato; `mqtt_backlog_drain_drained_messages`
conta soltanto i publish riusciti dei messaggi iniziali. I nuovi enqueue sono
registrati separatamente in `mqtt_backlog_drain_live_messages`, anche se il producer
fornisce un vecchio timestamp. `mqtt_backlog_drain_total_published` conta i publish
riusciti dalla queue durante la finestra, escludendo il retained online.

Il drain termina subito dopo l'ultimo messaggio del backlog originale, anche se
la queue contiene ancora messaggi live. Per esempio, con 50 iniziali e 5 enqueue
live, il completamento puo riportare drained=50, live_during_drain=5 e
queue_messages=5. I cinque live non sono ancora stati pubblicati: total_published_during_window=50.

Log NORMAL:

```text
MQTT: backlog drain started queued=50
MQTT: backlog drain progress remaining=25 drained=25 rate_hz=5.000
MQTT: backlog drain completed initial=50 drained=50 live_during_drain=5 duration_ms=8000 total_published_during_window=50 dropped=0
```

Progress e consentito solo per backlog iniziali >= 20 e al massimo ogni 5000 ms.
Non ci sono log per messaggio. `remaining` riguarda il backlog iniziale, non i live.
Se DROP OLDEST rimuove messaggi iniziali, non vengono contati come drenati:
`mqtt_backlog_drain_dropped_messages` e il campo `dropped` del log ne danno conto
alla chiusura. Un payload iniziale gia in-flight resta pendente fino all'esito
anche quando DROP OLDEST lo ha rimosso dalla queue; un successo conta come pubblicato.

Una disconnessione sospende l'episodio e i progress. Al reconnect riprende il
backlog originale, senza riavviare il conteggio o inglobare i nuovi enqueue.
La durata usa uptime monotono a 64 bit e include la pausa. Le metriche last drain
conservano l'ultimo episodio completato.

Il summary espone `backlog_draining`, `backlog_drain_count`, `backlog_remaining`
(solo iniziali ancora pendenti), `last_drain_messages`, `last_drain_duration_ms`,
`backlog_initial_messages`, `backlog_drained_messages`, `live_messages_during_drain`,
`total_published_during_window`. `queue_messages` continua a mostrare l'intera queue.
