# Telemetry V4: mobile e network

Nessuna modifica a `.proto`, tag o file generati. Il componente mobile usa schema_version=2.

## Sorgenti e scheduling

Non esisteva una cache CSQ/COPS. `ModemManager` ora conserva i risultati nel proprio
`ModemSnapshot.mobile_network`. `AT+CSQ` viene tentato al massimo ogni 10 secondi;
`AT+COPS?` al massimo ogni 60 secondi, con refresh richiesto dopo cambio CEREG,
reset o recovery. Il refresh attende comunque DATA_READY e un AT owner libero e stabile.
Non viene eseguito alcun nuovo comando di selezione operatore.

Le query usano `send()` e il parser/timeout/quarantine esistenti, esclusivamente su
ModemTask. Nessuna nuova task o accesso UART. I controlli rete e MQTT hanno precedenza;
le query possono quindi essere rinviate. Non si inseriscono tra topic, payload e publish.
Le scadenze radio usano l'uptime esteso a 64 bit; intervalli misurati dall'invio,
anche se il tentativo fallisce, evitando retry ravvicinati. MODEM_SETTLING,
recovery, bootstrap, quarantine e sincronizzazione AT impediscono queste query.

## Valori e osservazioni

| CSQ | RSSI dBm | relazione |
|---|---|---|
| 0 | -113 | AT_MOST |
| 1..30 | -113 + 2 × CSQ | EXACT |
| 31 | -51 | AT_LEAST |
| 99 | assente | nessun valore RSSI utilizzabile |

Il codice grezzo 99 è presente, con UNKNOWN_VALUE e tentativo OK. Un risultato
riuscito, incluso un risultato esplicitamente sconosciuto/non riportato, costituisce
un'osservazione: aggiorna observed_uptime_ms e rimuove invalidated. I flag nanopb
esterni `has_observation` rendono sempre presente il messaggio Observation;
il suo flag interno indica se è mai stata ricevuta un'osservazione valida.

Mai interrogato: has_attempt=false, has_observation=false, NEVER_OBSERVED.
ERROR/TIMEOUT/INVALID_RESPONSE aggiornano il tentativo, conservando valore,
timestamp e assenza dell'ultima osservazione. Il timestamp del tentativo completato
è il suo completamento; durante la transazione è disponibile quello dell'invio.
Un OK senza la risposta prevista è INVALID_RESPONSE.
QCRDY/reset o perdita di registrazione invalidano le osservazioni già presenti,
conservandole come storico; LINK_LOST sostituisce lo stato dell'ultimo tentativo
se esiste. La perdita di registrazione imposta NO_SERVICE. L'invalidazione non
inventa un primo tentativo o una prima osservazione. La sola chiusura PDP non
prova una perdita radio: non invalida automaticamente CSQ/AcT.

### AcT

Fonte: [SIM767XX Series AT Command Manual V1.01, §4.2.2, pagina 49](https://files.waveshare.com/wiki/SIM7670G-LTE-Cat-1-GNSS-HAT/SIM767XX_Series_AT_Command_Manual_V1.01.pdf),
già referenziato in `sim7670g_modem_spec.txt`.

| AcT | Technology |
|---|---|
| 0, 1, 3 | TWO_G |
| 2, 4, 5, 6, 8 | THREE_G |
| 7 | FOUR_G |
| altri | UNKNOWN, codice grezzo conservato, UNKNOWN_VALUE |

COPS senza AcT produce NOT_REPORTED e nessun cops_act. Il parser rispetta
le virgole all'interno del nome operatore tra virgolette.

## NetworkHealth

| Stato interno | Enum protobuf (prefisso NETWORK_STATE_) |
|---|---|
| offline, booting, sim_wait, configuring, recovery, modem_settling | INITIALIZE_MODEM |
| network_wait | REGISTER_NETWORK |
| packet_wait, data_open | ACTIVATE_PDP |
| online, comando di accensione/verifica alimentazione GNSS attivo | START_GNSS |
| online, preparazione/publish MQTT attivo | PUBLISH |
| online, MQTT abilitato ma non connesso | CONNECT_MQTT |
| online, altre attese | WAIT |

La precedenza per online segue l'ordine della tabella. START_GNSS non comprende
le query posizione periodiche. Non esiste una NetworkStateMachine separata.

`action_attempts` conta ogni transazione AT di controllo rete effettivamente
iniziata da ModemManager: bootstrap, SIM, configurazione, registrazione,
PDP, verifiche periodiche, sincronizzazione e recovery. Sono esclusi GNSS,
MQTT e le due query diagnostiche radio. `action_failures` conta i corrispondenti
esiti falliti, inclusi timeout e interruzioni; partial_success è un successo.
Sono contatori espliciti cumulativi nel boot, mai azzerati da clearRuntime/recovery,
non somme dei contatori di disconnessione o retry.

`publish_attempts` è incrementato da MqttService quando seleziona un messaggio
da trasmettere e inizia TOPIC (include status online, status accodati, radio e
telemetry). Comprende quindi anche errori nella preparazione topic/payload.
I retry sono nuovi tentativi; enqueue e scarti della coda non sono tentativi.
`publish_failures` riusa il contatore esistente: errori di preparazione/publish,
timeout o invalidazione durante un tentativo. Nessun doppio conteggio dopo invalidazione.

`last_publish_uptime_ms` riusa l'uptime a 64 bit del completamento con successo:
terminale OK e URC `+CMQTTPUB: 0,0` entrambi ricevuti, in qualunque ordine.
`last_publish_latency_ms` misura il tempo da inizio TOPIC a tale completamento,
inclusi topic, payload e attesa conferma. Esclude permanenza in coda, attesa
connessione e tentativi precedenti. Sottrazione unsigned a 32 bit per il wrap.
I fallimenti non modificano gli ultimi tempi di successo. Prima del primo successo
i due campi protobuf valgono zero (lo schema non prevede presenza opzionale).

## Concorrenza, freeze e logging

Solo ModemTask modifica radio e metriche. `publish()` pubblica insieme snapshot
rete/mobile e MQTT sotto il lock del manager. `networkSnapshots()` copia questa
coppia sotto lo stesso lock; `captureNetwork()` popola l'envelope per valore.
Nessun lock durante AT, encoding o publish MQTT. `MqttPublisher::telemetry()`
serializza immediatamente: i byte già accodati restano invariati durante backlog
e retry. Comportamento della coda e intervallo publish invariati.

Il summary a 60 secondi include CSQ, RSSI (unknown se assente), Technology,
AcT, età osservazione e invalidazione, contatori rete/publish e latenza.
L'età dell'ultimo publish usa il summary MQTT esistente. Le righe AT grezze
seguono il livello TRACE esistente; nessun logging CSQ ogni secondo in NORMAL.

## Verifica

`test/mobile_network_test.cpp` copre i boundary CSQ, 99, never observed, errori,
timeout, conservazione, invalidazione e ripristino, mapping AcT e stati rete,
scheduler/AT occupato/recovery/QCRDY, contatori operazioni e freeze attraverso
encoding, coda offline e decode protobuf.
`test/mqtt_service_test.cpp::publishMetrics` verifica tentativi, errore in
preparazione, completamento confermato e latenza non nulla (60 ms).
`test/diagnostic_logger_test.cpp` verifica i valori del nuovo summary e la
distinzione tra dato assente e zero, mantenendo i controlli di frequenza del log.
Le fixture con tracce AT esatte di recovery e MQTT rinviano le query opzionali;
lo scheduling radio è verificato separatamente dalla nuova suite di integrazione.

## File interessati

- `include/mobile_network_cache.h`: parsing, conversioni e semantica osservazioni.
- `include/telemetry_network.h`: mapping stati e copia nell'envelope.
- `include/modem_manager.h`, `src/modem_manager.cpp`: cache, scheduler, contatori e snapshot coerenti.
- `include/mqtt_service.h`, `src/mqtt_service.cpp`: tentativi, fase publish e latenza.
- `src/main.cpp`: cattura rete/mobile al momento della creazione envelope.
- `src/diagnostic_logger.cpp`: estensione del summary esistente.
- `test/mobile_network_test.cpp`: nuova suite radio/network e freeze.
- `test/mqtt_service_test.cpp`: metriche MQTT e fixture con tracce AT isolate.
- `test/diagnostic_logger_test.cpp`: nuovi campi del summary ai tre livelli log.
- `test/modem_robustness_test.cpp`, `test/modem_startup_test.cpp`: isolamento delle tracce recovery/startup dalle query diagnostiche opzionali.
- `test/run_host_tests.ps1`: esecuzione nuova suite in entrambe le modalità log.
- `docs/mobile_network.md`: definizioni, sorgenti e mapping.

## Risultato verifica (20 ottobre 2026)

- Build PlatformIO `esp32-s3-devkitc-1`: SUCCESS; RAM 53.508 byte, flash 383.657 byte.
- Suite host CAN, PSRAM queue, protocollo, LED, QCRDY storm, modem manager,
  robustezza, startup, Mobile/Network, I2C, GNSS e MQTT: superate.
- Mobile/Network e suite modem eseguite con APP_DEBUG_LOGS=0 e 1.
- Diagnostica rieseguita dopo aggiornamento delle aspettative del summary:
  superata con APP_LOG_LEVEL=0, 1 e 2.
- `git diff --check`: superato. Nessuna verifica sul modem fisico eseguita.
