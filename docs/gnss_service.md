# GNSS SIM7670G

La migrazione precedente era incompleta: `GnssService` era gia collegato al manager,
ma i test usavano ancora `gnss_.powered` e il runner non compilava i nuovi sorgenti.
La sostituzione completa quel percorso, senza introdurre una seconda UART.

`ModemTask` e l'unico writer del servizio e l'unico transactor AT. Avvia il servizio
dopo la creazione della task; `tick()` gli assegna le pause della macchina di rete.
Recovery, settling QCRDY, risincronizzazione e comandi di rete dovuti hanno precedenza.
MQTT non e un prerequisito; durante questa fase diagnostica la rete cellulare lo e.
Il gate nella ModemTask usa lo stato autorevole del manager: interfaccia AT stabile,
SIM pronta, CEREG 1/5, CGATT=1, servizio NETOPEN verificato e stato ONLINE/DATI PRONTI.
Negli altri stati il servizio resta UNKNOWN/deferred, senza query o accensioni GNSS.
Al primo DATI PRONTI si avvia una finestra non bloccante di 1500 ms; QCRDY,
perdita SIM/rete/aggancio/NETOPEN, quarantena o cambio di stato la annullano.
La ripresa richiede una nuova finestra intera dopo la riconferma del servizio dati.
`send()` rivalida il gate prima del TX; un risultato GNSS arrivato dopo la perdita
dei requisiti viene scartato dal servizio, mantenendo l'ownership AT fino al termine.
Non esistono reset modem o power-off automatici nel servizio.

Stati: UNKNOWN -> `AT+CGNSSPWR?` -> OFF oppure ON.
OFF -> STARTING tramite `AT+CGNSSPWR=1` -> ON solo dopo OK.
Errori di alimentazione riportano a UNKNOWN, con retry 1/2/5 secondi e nuova query
prima di un altro set. ON usa una sola query di posizione ogni 2000 ms dalla completion:
`AT+CGNSSINFO` preferito, `AT+CGPSINFO` come fallback di sessione.
Dopo tre query fallite si riverifica l'alimentazione, senza power cycle se gia ON.
QCRDY interrompe la conoscenza locale; l'ultimo fix resta disponibile. Il polling
riprende da CGNSSPWR? solo dopo recovery cellulare, DATI PRONTI e finestra stabile.
GNSS gia acceso viene riusato; se la query conferma 0 viene acceso una volta.
Le costanti `gnss_config::GNSS_NETWORK_STABLE_DELAY_MS` (1500) e
`gnss_config::GNSS_POLL_INTERVAL_MS` (2000) sono in include/gnss_service.h.

Lo stato logico `GnssMetrics::gnss_state` e distinto dall'alimentazione:
UNKNOWN quando il modem non e verificabile, OFF quando spento, STARTING durante
la richiesta di accensione, SEARCHING quando acceso senza alcun fix, FIXED con
un fix fresco e STALE quando l'ultimo fix supera `fresh_threshold_ms` (2000 ms).
Un no-fix dopo una posizione valida conserva il fix: resta FIXED fino alla soglia,
poi STALE. UNKNOWN/OFF/STARTING hanno precedenza sulla freschezza della posizione.
`has_fix` e il flag di validita dello snapshot esistente; senza fix vale false,
`stale()` vale false e age=0 e solo il valore sentinella, non un'eta valida.

`+CGPSINFO: ,,,,,,,,` o un report CGNSSINFO vuoto seguito da OK e un comando riuscito senza fix: incrementa
successi/no-fix, non errori AT/parser o recovery. Nessun limite alla ricerca,
nessun power cycle automatico. Il polling diagnostico resta a 2000 ms dalla completion,
rinviabile dai comandi di rete prioritari e sempre serializzato dalla ModemTask.
Le transizioni logiche hanno log INFO; il no-fix ordinario rimane solo nei Debug AT.
Durante SEARCHING la diagnostica INFO arriva dopo 30, 60, 120 s e poi ogni 120 s,
senza raffiche di messaggi arretrati se la task o il canale erano occupati.
`gnss_searching_since_ms` indica l'ingresso nella ricerca ed e azzerato all'uscita;
lo stato distingue una ricerca iniziata a uptime zero dall'assenza di ricerca.
`gnss_query_errors` espone lo stesso contatore di `gnss_query_failures` per compatibilita.
Le altre metriche conservano query, no-fix, aggiornamenti, ultimo fix e sua eta.
`gnss_position_valid` e `gnss_position_stale` descrivono separatamente l'ultima
posizione: durante QCRDY `gnss_state` resta UNKNOWN, ma un fix precedente conserva
coordinate, qualita, UTC e uptime. Eta/stale continuano ad aggiornarsi nei lettori
e nella telemetria senza nuove transazioni UART; nessun cambiamento al protobuf.

Ogni QCRDY registra prima della sospensione fase GNSS/NETWORK/IDLE, ultimo comando,
CEREG, aggancio, disponibilita NETOPEN verificata e stato GNSS. ModemSnapshot espone
`qcrdy_total`, `qcrdy_during_gnss/network/idle`, `qcrdy_last_uptime_ms` a 64 bit e
`last_at_before_qcrdy`; i contatori preesistenti rimangono disponibili.
La fase indica il proprietario attivo, non una deduzione sulla causa del QCRDY.
Il log evento include `gnss_queries_since_last_qcrdy` prima di azzerarlo, e i tempi
`time_since_gnss_power_on_ms` / `time_since_last_gnss_query_ms`.
Il power-on e datato solo quando il suo OK e osservato, non quando una query
trova il GNSS gia acceso: i flag `gnss_power_on_observed` / `gnss_query_observed`
distinguono dati ignoti e timestamp zero validi. I tempi storici sono preservati
durante QCRDY per la correlazione; non certificano alimentazione ancora presente.
Nessuna diagnostica aggiunge query, reset o power cycle.

## Capability e qualita CGNSSINFO

La fonte per il layout e il manuale SIMCom SIM767XX V1.01, sezione 21.2.17,
pp. 340-341, distribuito per questa scheda:
https://files.waveshare.com/wiki/ESP32-S3-SIM7670G-4G/SIM767XX_Series_AT_Command_Manual_V1.01.pdf
L'ordine documentato e mode, GPS, GLONASS, Galileo, BeiDou, lat, N/S, lon, E/W,
data, UTC, quota, velocita, rotta, PDOP, HDOP, VDOP, NoSV.
I conteggi delle costellazioni sono satelliti visibili; NoSV e il numero usato
nel posizionamento. Non viene inventata una somma dei conteggi visibili.

`gnss_capability` parte da UNKNOWN. Una risposta riconosciuta, anche vuota,
conferma CGNSSINFO_SUPPORTED. Due terminali negativi espliciti portano a
CGPSINFO_FALLBACK; un singolo ERROR non basta. Timeout, perdita UART e QCRDY non
sono prove di comando non supportato. Una risposta completa con layout non
riconosciuto seleziona subito il fallback. La successiva query usa CGPSINFO,
rispettando il polling/backoff esistente: non vengono interrogati entrambi per poll.
La prima risposta CGNSSINFO riconosciuta senza errori di campo e loggata raw a DEBUG,
una volta per sessione, anche se il modem e ancora senza fix.

Il parser ha buffer e numero di token limitati; accetta il layout SIM767XX con
14..18 campi (coda qualita opzionale), campi vuoti e spazi fra campi. Un report
interamente vuoto non viene interpretato come formato non supportato. Non tenta
di indovinare spostamenti delle colonne di altre famiglie. Mode assente/0/1
non aggiorna il fix; mode invalido e diagnosticato senza pubblicare coordinate.
Solo mode 2/3 permette un fix, con coordinate, emisferi e range validi.

Il manuale descrive coordinate decimali, ma il suo esempio usa gradi/minuti.
Il parser distingue le rappresentazioni dalla larghezza della parte intera:
4/5 cifre per gradi/minuti, 1..2/1..3 per gradi decimali. Formati misti o
ambigui sono rifiutati. Il log reale fornito conferma coordinate decimali e 18 campi:
`3,10,07,00,12,40.961151,N,16.918676,E,151026,222735.839,232.7,1.14,133.23,1.39,1.05,0.91,9`.
Entrambi i payload reali e il no-fix a otto virgole sono ora fixture di regressione.
Il parser compatibile esistente non richiede modifiche per questi valori.

Conteggi interi 0..255 e DOP finiti >=0 hanno flag di validita indipendenti;
campi opzionali errati sono diagnosticati, senza scartare un fix con mode e
coordinate validi. Non si applicano soglie DOP per filtrare posizioni.
I valori di qualita appartengono all'ultimo fix e sono preservati con esso
durante no-fix/recovery, senza ringiovanire timestamp ripetuti.

`suspend()` conserva la capability, anche per QCRDY e recovery software.
`resetSession()` la riporta a UNKNOWN e riabilita il log raw: viene chiamato
al cambio di sessione radio gia definito dal manager (CFUN=0 confermato).
Una nuova istanza ESP32 parte comunque da UNKNOWN e verifica prima l'alimentazione.
Un futuro controllo hardware di power cycle dovra chiamare lo stesso hook;
un riavvio spontaneo non e identificabile con certezza dal solo QCRDY.
`prefer_cgnssinfo=false` permette di mantenere esplicitamente il percorso legacy
(usato dai test di regressione CGPSINFO), senza alterare il parser originale.

GpsData aveva gia qualita ai tag 6..14: vengono popolati senza rinumerarli.
Si aggiungono solo i flag di presenza 25..33 per mode, cinque conteggi e tre DOP;
assenza e zero reale restano distinguibili. Il formato CGPSINFO lascia questi
flag false. Nessun nuovo envelope o cambiamento ai tag esistenti.

Il parser valida coordinate, emisferi, nove campi e numeri finiti. L'UTC usa
esclusivamente `GnssTime`. Una posizione con UTC o campi opzionali non validi resta
utilizzabile, con flag espliciti e diagnostica. No-fix e risposte malformate non
cancellano la posizione precedente. Un timestamp UTC identico o precedente non
ringiovanisce il fix. Senza UTC, coordinate diverse forniscono evidenza di nuova
misura; una posizione ferma senza UTC non puo essere distinta da un fix congelato.

Gli snapshot e le metriche sono copiati sotto un breve spinlock FreeRTOS, mai
mantenuto durante una transazione UART. Fresh significa eta <= 2000 ms; dopo la
soglia il fix resta valido ma stale. A 10 secondi viene emesso un warning una volta
per fix. Le metriche includono query, errori, no-fix, aggiornamenti e ripetizioni.

`captureGnss(envelope, ModemManager::instance().gnssSnapshot(), now_uptime_ms)`
popola `TelemetryEnvelopeV4` esclusivamente dalla RAM al momento della creazione.
`now_uptime_ms` deve avere la stessa origine monotona del modem, estesa a 64 bit.
Il chiamante serializza con `pb_encode`; il futuro backlog conservera quei byte.
Le coordinate restano double nello snapshot e float sul wire per compatibilita.
La velocita passa esplicitamente da knots a km/h moltiplicando per 1.852.
I tag GpsData 1..15 restano invariati; i nuovi tag 16..24 rappresentano stale,
UTC, timestamp, eta, ricezione e validita di quota/velocita/rotta.
Il repository non ha ancora una pipeline CAN/batteria o una coda telemetry operativa:
questa funzione ne costituisce il punto di integrazione senza inventare dati sensore.

Bindings nanopb in `lib/TelemetryProto/src`, rigenerabili con
`python tools/generate_nanopb.py` usando nanopb 0.4.9.1 e grpcio-tools.
Gli altri due proto restano invariati.

Verifica: `powershell -NoProfile -ExecutionPolicy Bypass -File test/run_host_tests.ps1`.
Le suite modem verificano priorita, URC e recovery; la suite GNSS copre alimentazione,
errori/timeout/QCRDY, parser, UTC, no-fix, congelamento, fresh/stale, power cycle,
snapshot concorrenti e round trip nanopb con payload precedente immutato.
Sono inoltre verificati gli stati logici, 6 minuti di no-fix senza errori,
le scadenze dei log diagnostici, e oltre 120 s di no-fix nel manager con controlli
CEREG/CGATT/NETOPEN intercalati, senza recovery o riaccensioni GNSS.
Gli stub host usano un mutex reale per esercitare le copie concorrenti.
La suite startup verifica tutti i prerequisiti del gate, ritardo e cancellazione,
rollover del timer, QCRDY su tutte e tre le operazioni GNSS, perdita rete e ripresa
solo dopo NETOPEN riconfermato + 1500 ms, contatori per fase e ownership esclusiva.
I test del servizio verificano polling predefinito a 2 s e diagnostica temporale;
i test legacy con rate esplicito a 1 s restano regressioni del vecchio percorso.
La verifica elettrica/radio e l'acquisizione satellitare richiedono hardware reale.
