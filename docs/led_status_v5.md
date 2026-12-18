# WaveCar v5: LED RGB di stato

Implementazione del 30 ottobre 2026, GPIO38, NeoPixel RGB esistente.
Il solo task StatusLed aggiorna il driver ogni 10 ms; CAN e modem non comandano
il pixel. Nessuna nuova libreria o modifica al Protobuf, alla macchina LTE,
al proprietario UART, al polling GNSS o al backend.

## Colori e priorita

| Indicazione | Colore / animazione | Significato |
| --- | --- | --- |
| Boot | Blu fisso | Prima della gestione ordinaria dello stato modem |
| LTE/dati assenti, registrazione, recovery, QCRDY | Giallo, 600 ms acceso / 600 ms spento | Rete/dati non pronti; nessun overlay publish |
| Dati pronti, MQTT assente o in riconnessione | Ciano, 600 ms acceso / 600 ms spento | Sessione MQTT non attiva |
| LTE/dati e MQTT pronti | Verde fisso | Connessione disponibile |
| Snapshot pubblicato, CAN e GNSS validi | Flash bianco, 120 ms | Tutte le parti confermate dal modem |
| Snapshot pubblicato, CAN valido, GNSS assente/non valido | Flash arancione, 120 ms | Tutte le parti confermate dal modem |
| Snapshot pubblicato, CAN non valido | Flash rosso, 120 ms | Priorita rispetto all'assenza GNSS |
| Errore critico | Rosso, 100 ms acceso / 100 ms spento | Errore applicativo esplicito, UART non inizializzabile o PSRAM assente |
| LTE/MQTT connessi senza publish confermati per 30 s | Rosso, 100 ms acceso / 100 ms spento | Stato degradato, ripristinato al successivo publish confermato |

Priorita: errore critico / timeout publish, overlay del publish completo, stato
base. Ogni disconnessione cancella subito l'overlay; al termine del flash si usa
lo stato base corrente. QCRDY produce giallo di recovery, senza flash rosso dedicato.
L'assenza GNSS, una singola pubblicazione fallita e gli errori transitori LTE non
attivano l'errore critico. L'assenza PSRAM e invece critica: la coda non puo
accettare payload e non esiste un fallback di allocazione in RAM interna.

Esiste un solo overlay, senza coda: i completamenti ravvicinati durante i suoi
120 ms sono accorpati ignorando i nuovi eventi, senza estenderne la scadenza.
Il task non attende il completamento del flash. Con il livello predefinito i
valori RGB sono blu 000026, giallo 262600, ciano 002626, verde 002600,
bianco 262626, arancione 261300, rosso 260000.

## Freschezza e congelamento dello stato

CAN valido richiede MCP2515 rilevato, healthy e Listen Only verificato nei registri
CANSTAT/CANCTRL dall'unico task proprietario SPI. Il nuovo campo RAM listen_only
viene attivato dopo lo startup verificato e cancellato in ogni percorso di guasto.
Il controllo hardware periodico gia presente nel drain RX disabilita il controller
se perde Listen Only. Non si aggiungono letture SPI dal producer o dal LED.

La copia CAN congelata per l'epoca deve contenere almeno un frame dati osservato,
non RTR, con timestamp monotono non futuro ed eta <= 3000 ms all'envelope.
DLC zero e valido. I vecchi ID nello store, da soli, non indicano disponibilita.
La verifica usa la stessa copia del batcher usata per generare i payload, senza
rileggere lo store vivo tra le parti. I log LED, limitati a uno ogni 10 s,
distinguono controller guasto/disabilitato da controller healthy con bus silenzioso.
Entrambi determinano rosso al completamento dello snapshot.

GNSS valido richiede ricevitore ON, posizione disponibile, nessuna risposta
esplicita no-fix ancora attiva (consecutive_no_fix == 0) e nessuna staleness nelle
metriche RAM campionate alla creazione. Il publisher verifica inoltre i campi
congelati dell'envelope: has_gps, fix_valid, !stale, coordinate finite entro
[-90,90] e [-180,180], timestamp del fix non futuro, age_ms e differenza tra
uptime envelope e fix_uptime_ms <= GNSS_FIX_FRESHNESS_MS (5000 ms).
Si riutilizzano captureGnss e la soglia GNSS esistenti; non si rinfresca un fix
quando viene letto dalla cache o quando viene pubblicato. L'assenza di fix non
implica un guasto hardware.

PublishLedMetadata contiene boot_id, snapshot_id, indice/totale parti e tre
booleani (v5, CAN valido, GNSS valido). Viene copiato nella Entry della coda e nel
messaggio in-flight insieme ai byte serializzati. Non contiene puntatori al
producer. Il contesto e identico per tutte le parti di un'epoca. La coda non
riclassifica il backlog in base ai sensori correnti e non decodifica Protobuf
nella callback. Il solo overload v5 partecipa ai flash: v4, radio, status/online
possono essere pubblicati normalmente, senza flash sensori. Chiamanti v5 che non
forniscono disponibilita sensori ricevono una classificazione conservativa.

## Eventi MQTT, backlog e multipart

Il punto di ingresso e MqttService::complete, Step::publish, soltanto dopo
trasporto riuscito, risultato CMQTTPUB del client 0 visto e uguale a zero,
nessun fault e nessuna invalidazione. Il completamento richiede anche il terminale
AT: un semplice OK, un URC di altro client, enqueue, serializzazione, trasferimento
payload e acknowledge della coda non producono flash.

La conferma finale di qualsiasi publish aggiorna soltanto la liveness del LED.
Per telemetria v5, confirmed(inflight) aggiorna un tracker posseduto esclusivamente
dal task modem, separato dalla rimozione acknowledge. Il tracker ha dimensione
costante: una identita boot/snapshot, un prossimo indice e un flag di invalidita.
Sfrutta la proprieta FIFO del producer attuale: parti contigue, ordinate, da zero.
I messaggi non v5 interposti non cambiano il tracker. Non supporta producer che
interlaccino parti di epoche diverse: in quel caso puo sopprimere flash, mai
interpretare un gruppo parziale come completo.

La prima parte deve avere indice zero; indici, totale e classificazione devono
essere coerenti fino all'ultima. Si segnala una sola volta al raggiungimento del
totale. Un singolo envelope segue la stessa regola con part_count=1.
Un indice mancante dopo DROP OLDEST, discard oversize o enqueue fallito impedisce
il completamento. Anche una copia in-flight gia espulsa dalla coda viene esclusa.
La verifica della presenza e linearizzata sotto il lock coda al completamento.
Gli ID coda crescenti sopprimono callback duplicate/tardive gia completate.

Un fallimento o invalidazione della transazione topic/payload/publish invalida
l'epoca tracciata. La politica e prudente: anche se il retry della parte fallita
riesce successivamente, quell'epoca non emette un flash; l'epoca successiva puo
emetterlo regolarmente. I byte restano accodati e i retry/reconnect esistenti non
vengono bloccati o ritardati per il LED. Una disconnessione tra due parti non
fallite mantiene le conferme gia ottenute. Riavviando l'ESP32 coda e tracker sono
vuoti; boot_id evita ambiguita tra epoche di boot differenti.

**Un risultato positivo CMQTTPUB non e una conferma di ricezione del backend**,
in particolare per la telemetria QoS0. Bianco/arancione/rosso descrivono i sensori
dell'epoca per cui il modem ha completato tutte le pubblicazioni. Verde descrive
la connessione LTE/MQTT. Non sono ACK applicativi, ne prove di ingestione o
persistenza sul server.

## Parametri

Configurabili come build_flags -D nell'header status_led_service.h:

| Parametro | Default | Uso |
| --- | ---: | --- |
| STATUS_LED_FLASH_MS | 120 | Durata overlay non bloccante |
| STATUS_LED_BRIGHTNESS | 38 | Intensita RGB massima, 1..255; arancione G=valore/2 |
| STATUS_LED_CAN_FRESH_MS | 3000 | Eta massima frame dati CAN |
| STATUS_LED_PUBLISH_TIMEOUT_MS | 30000 | Massima assenza di conferme con connessioni attive |
| gnss_config::GNSS_FIX_FRESHNESS_MS | 5000 | Soglia condivisa GNSS gia esistente |
| STATUS_LED_COLOR_TEST | 0 | Diagnostica driver preesistente, opt-in; sovrascrive temporaneamente i colori |

La scala e applicata dal servizio: nessun setBrightness ripetuto nel driver.
Il timeout parte dal primo tick operativo o dall'ultima conferma modem della
connessione corrente e usa sottrazioni unsigned per il wrap millis. Una nuova
connessione apre una nuova finestra; un publish fallito non azzera il timer.
Il rosso degradato e reversibile senza riavvio. Le metriche e i log MQTT esistenti
mostrano eta ultimo publish, queue, drop, errori e contatori; il LED non attiva
recovery aggiuntive. Il LED e protetto da portMUX, il tracker da owner unico.

## Verifica e limiti

I test host coprono boot, rete, MQTT, tre flash e precedenza CAN, timeout e
ripristino, overflow del clock, scadenza e accorpamento overlay, perdita connessione,
enqueue senza publish, stato originale del backlog, coordinate GNSS non finite,
stale/future/no-fix, CAN silenzioso/RTR/DLC0/stale/futuro e congelamento della copia.
I test del trasporto controllano il punto finale CMQTTPUB, client errato, OK senza
URC, fallimento e risultato positivo tardivo. I test multipart controllano tutte le
parti, parte mancante/scartata/fallita, retry e duplicati, espulsione in-flight.
Le regressioni comprendono driver NeoPixel reale su host, driver CAN passivo,
codec v4/v5, PSRAM, modem/LTE/QCRDY, GNSS, I2C e diagnostica.

Risultati di esecuzione della sessione:

- Suite completa `test/run_host_tests.ps1`: superata, incluse regressioni modem
  con debug 0/1 e diagnostica ai livelli 0/1/2.
- Ripetizione mirata CAN (quattro combinazioni IRQ/log, capacita 2304/32) e LED
  dopo le ultime aggiunte: superata.
- Test coda PSRAM con metadati, backlog, multipart e GNSS: superato anche dopo
  l'introduzione del controllo esplicito di disponibilita del ricevitore.
- `python -m unittest discover -s test -p test_serial_logger.py`: 10 test superati.
- Build PlatformIO ESP32-S3 finale: riuscita, RAM statica 201336/327680 byte
  (61,4%), flash 396073/3342336 byte (11,9%). Incremento RAM statica di 6504
  byte rispetto alla base documentata (194832), principalmente metadati per 200 entry.
- `git diff --check`: superato.

Log locali riproducibili in `.pio/led_v5_host_results.log`,
`.pio/led_v5_can_results.log`, `.pio/led_v5_status_results.log`,
`.pio/led_v5_python_results.log`, `.pio/led_v5_build_results.log`.

File modificati: `include/status_led_service.h`, `src/status_led_service.cpp`,
`include/mqtt_publisher.h`, `src/mqtt_publisher.cpp`, `src/mqtt_service.cpp`,
`src/main.cpp`, `include/telemetry_can.h`, `src/telemetry_can.cpp`,
`include/mcp2515_spi_test.h`, `src/mcp2515_spi_test.cpp`,
`test/status_led_service_test.cpp`, `test/mqtt_queue_psram_test.cpp`,
`test/mqtt_service_test.cpp`, `test/can_telemetry_test.cpp`,
`test/mcp2515_service_test.cpp`, `docs/status_led.md` e questo documento.
Il driver NeoPixel e i suoi test restano quelli esistenti.

Richiedono Waveshare reale: ordine fisico RGB, visibilita del flash a luminosita
moderata, temporizzazione sul pixel, bus CAN silenzioso/attivo e guasti SPI,
perdita Listen Only, jitter RX e overflow, GNSS in garage/galleria, perdita 4G,
backlog e multipart sul SIM7670G, timeout publish, stack high-water mark e memoria
residua. La modalita hardware e l'ultima osservazione del task RX: un guasto
successivo al campionamento non puo cambiare retroattivamente uno snapshot.
I due campionamenti RAM CAN/controller e GNSS non sono una transazione atomica
tra periferiche fisiche. Non e possibile verificare la consegna backend con il
solo CMQTTPUB. Nessun flash firmware, accesso al broker o modifica backend.
