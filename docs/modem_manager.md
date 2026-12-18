# Gestione SIM7670G

La fonte primaria rimane docs/sim7670g_modem_spec.txt, letta integralmente e
lasciata invariata. Questo documento descrive l'integrazione.

## Vincoli e analisi iniziale

- Waveshare ESP32-S3-SIM7670G-4G V2, SIM7670G-MNGV, firmware V1.9.05.
- UART1, ESP TX GPIO18, RX GPIO17, 115200, 8N1, nessun controllo di flusso; comandi con CR.
- Contesto PDP 1, tipo IP, APN internet. Non usare ctnet.
- AT, ATI, CPIN?, CFUN?, CSQ, CGDCONT, CEREG, CGATT?, COPS, CNSMOD,
  CEER, NETOPEN e CNBP? sono descritti come funzionanti nella specifica.
  CMEE=2 e CEREG=2 fanno parte della sequenza richiesta.
- CNMP e CENG restituiscono ERROR sul firmware reale: nessun uso nel codice.
  Non cambiare CNBP, non fare scansioni operatori all'avvio.
- CEREG supporta n=0..2. Registrazione valida stat=1 o 5.
- CGATT=1 è distinto dalla registrazione. Un IP CGNAT è normale.
- NETOPEN? restituisce stato 0=chiuso/1=aperto; l'URC di NETOPEN usa 0=successo.
  ERROR e timeout di una scrittura non dimostrano che non sia stata applicata.
- GNSS ha alimentazione e stato separati: CGNSSPWR, CGPSINFO, CGNSSINFO;
  CGNSSTST e CGNSSPORTSWITCH riguardano l'uscita e l'instradamento NMEA. Qui si usa
  CGNSSINFO su richiesta e non si abilita NMEA continuo.
- DIP 4G ON; niente manipolazione GPIO22/GPIO33 e niente spegnimento e riaccensione.
- Analisi incrementale delle risposte, URC durante i comandi, attese progressive fra tentativi e osservazione prima
  dei reset. Nessuna dipendenza applicativa dalla disponibilità Internet.

Il codice precedente era tutto in main.cpp. Un solo ciclo applicativo possedeva la UART,
ma bloccava anche l'applicazione per avvio e ripristino. Cancellava dati in ingresso e notifiche URC
prima di ogni comando, cercava sequenze di testo nel buffer, verificava APN per sottostringa
senza controllare CID/tipo, e chiamava dati pronti "Internet pronto".
Non erano implementati client MQTT/TCP, CAN, GNSS, Protobuf o gestione della memoria locale.
Il vecchio test dipendeva da un file di intestazione manual_protocol.h inesistente.

La specifica parla di ESP-IDF, mentre platformio.ini usa Arduino:
il framework è conservato e la gestione usa driver UART ESP-IDF e FreeRTOS.
Il profilo esistente è DevKitC da 8 MB senza PSRAM; Waveshare documenta 16 MB
flash/8 MB PSRAM. Questa differenza richiede conferma del profilo della scheda
prima di usare memoria aggiuntiva; non sono state cambiate le impostazioni.

Riferimenti ufficiali consultati:
- https://docs.waveshare.com/ESP32-S3-SIM7670G-4G
- https://files.waveshare.com/wiki/SIM7670G-LTE-Cat-1-GNSS-HAT/SIM767XX_Series_AT_Command_Manual_V1.01.pdf

Il manuale conferma risposte alle interrogazioni CEREG distinte dalle notifiche URC (cap. 5.2.1), NETOPEN asincrono e timeout
predefinito di 120 s (13.2.1), CSOCKSETPN=1,1 (13.2.17), GNSS (21.2).
Nessuna indicazione generica prevale sui comandi esclusi dal firmware reale.
Il timeout NETOPEN precedente di 10 s era inferiore al massimo documentato.

## Componenti e API

- include/app_log.h: livelli Debug, Info, Warning ed Error condivisi fra applicazione
  e modem, con abilitazione dei Debug configurata in platformio.ini.
- include/modem_config.h: timeout e intervallo retry del probing AT, e tempi QCRDY.

I nomi delle funzioni, degli stati e dei campi nel codice restano invariati.
La tabella seguente ne spiega il significato in italiano.

| Nome nel codice | Significato |
|---|---|
| ModemManager | Componente che gestisce il modem |
| ModemTask | Attività FreeRTOS proprietaria della UART modem |
| begin() | Avvia la gestione del modem |
| request() | Accoda una richiesta senza attendere l'esecuzione |
| snapshot() | Legge una copia coerente dello stato attuale |
| isModemReady() | Il modem risponde ai comandi AT |
| isSimReady() | La SIM è pronta |
| isNetworkRegistered() | Il modem è registrato sulla rete mobile |
| isPacketAttached() | Il servizio dati a pacchetto è agganciato |
| isDataReady() | Il servizio dati è pronto |
| isBackendConnected() | Il client ha confermato la connessione al server remoto |
| getModemState() | Restituisce lo stato del supervisore modem |
| gnssSnapshot() | Legge l'ultima risposta GNSS e lo stato di alimentazione |
| gnss_power_on / gnss_power_query / gnss_position | Attivazione compatibile del servizio GNSS autonomo |
| backend_up / backend_down | Connessione al server stabilita / interrotta |

Termini tecnici ricorrenti:

- UART: collegamento seriale fra ESP32 e modem.
- URC: notifica spontanea del modem, che può arrivare durante un comando.
- APN: nome del punto di accesso alla rete dati dell'operatore.
- Contesto PDP: configurazione del collegamento dati mobile, identificata dal CID.
- Task: attività eseguita dal sistema operativo FreeRTOS.
- Backend: server remoto che riceve la telemetria.
- ACK: conferma di ricezione, necessaria per eliminare un messaggio dalla coda.
- Fix GNSS: posizione geografica calcolata dal ricevitore satellitare.
- Timeout: scadenza del tempo massimo di attesa.
- Backoff: aumento progressivo dell'attesa fra tentativi falliti.
- Buffer: area di memoria temporanea.

- src/main.cpp: inizializzazione ed elaborazione ogni 100 ms, indipendenti dalla rete;
  punti d'integrazione con e senza rete conservati.
- include/modem_manager.h e src/modem_manager.cpp: unica istanza di ModemManager,
  unica attività FreeRTOS che installa/legge/scrive UART; transazioni, URC, stato e ripristino.
- include/modem_protocol.h: ricostruzione delle righe, risultati finali, CEREG, CID/tipo/APN esatti,
  temporizzazioni con gestione del riavvolgimento del contatore e attese progressive; senza driver hardware.
- test/manual_protocol_test.cpp: test nativi del protocollo.
- test/modem_manager_test.cpp: vero manager con driver e attività FreeRTOS simulati.
- test/host/driver/uart.h, test/host/esp_log.h, test/host/freertos/FreeRTOS.h,
  test/host/freertos/queue.h, test/host/freertos/task.h: simulazioni dei driver usate solo nei test su PC.
- test/run_host_tests.ps1: compila ed esegue i test con avvisi del compilatore trattati come errori.

Chiamare begin() una volta in setup, prima di avviare i client. Il risultato
indica la creazione dell'attività FreeRTOS, non che il modem sia pronto. Gli errori di
inizializzazione UART sono registrati nei messaggi diagnostici e lasciano l'applicazione senza rete.
isModemReady(), isSimReady(), isNetworkRegistered(), isPacketAttached(),
isDataReady(), isBackendConnected(), getModemState() e snapshot() non aspettano
la rete. Lo snapshot è una copia coerente dello stato, protetta da una sezione critica;
solo ModemTask modifica lo stato autorevole.

request() è non bloccante: false significa coda piena/non disponibile.
GNSS usa una coda di 8 richieste; gli eventi del server remoto usano una coda distinta
di 8 elementi, elaborata anche mentre un comando lungo è in attesa.
Gestire false senza cicli continui di tentativi.
Nessuna API espone accesso diretto alla UART.

GNSS parte nella ModemTask solo dopo DATI PRONTI e 1500 ms di rete stabile:
SIM pronta, CEREG 1/5, CGATT=1 e NETOPEN verificato. Poi verifica l'alimentazione
e interroga CGNSSINFO ogni 2 s (CGPSINFO resta fallback). Le richieste legacy attivano il servizio,
senza forzare accensioni o interrogazioni aggiuntive. `gnssSnapshot()` restituisce
l'ultimo fix decodificato; `has_fix` resta true anche quando il fix diventa stale.
Vedere [gnss_service.md](gnss_service.md) per semantica e integrazione protobuf.
In questa fase diagnostica GNSS resta sospeso in SIM_WAIT e durante configurazione,
ricerca rete e recovery; un QCRDY annulla la finestra e richiede nuova verifica dati.
L'ultimo fix resta leggibile anche con GNSS hardware UNKNOWN e puo diventare stale.
Una transazione AT pendente
occupa il canale: NETOPEN/COPS possono ritardare le interrogazioni fino a 120 s.
Il sottosistema GNSS hardware e l'elaborazione applicativa restano attivi.

Il futuro ConnectionManager deve estendere le richieste tipizzate del manager
per TCP/MQTT, senza scrivere UART. Dopo connessione reale invia backend_up;
alla disconnessione backend_down. La perdita della connessione al server remoto non modifica la radio.
Il campo backend_connected rimane false fino a un evento esplicito: NETOPEN da solo non
dimostra raggiungibilità Internet.

## Macchina a stati

OFFLINE -> BOOTING -> SIM_WAIT -> CONFIGURING -> NETWORK_WAIT
        -> PACKET_WAIT -> DATA_OPEN -> ONLINE

Le etichette corrispondenti nei messaggi diagnostici sono:

| Stato | Etichetta italiana |
|---|---|
| OFFLINE | NON DISPONIBILE |
| BOOTING | AVVIO |
| SIM_WAIT | ATTESA SIM |
| CONFIGURING | CONFIGURAZIONE |
| NETWORK_WAIT | ATTESA RETE |
| PACKET_WAIT | ATTESA AGGANCIO DATI |
| DATA_OPEN | APERTURA SERVIZIO DATI |
| ONLINE | DATI PRONTI |
| RECOVERY | RIPRISTINO |
| MODEM_SETTLING | MODEM_SETTLING |

Alla prima inizializzazione completa di UART1, synchronizeUartRx() svuota RX,
attende 100 ms e svuota nuovamente RX, coda eventi UART e parser. I byte residui
e gli eventi precedenti al primo AT vengono scartati senza errori di protocollo.
Il log Debug conferma: "UART RX sincronizzata; buffer iniziale svuotato".
Questa pulizia non viene ripetuta nei normali retry. Un QCRDY durante il probing
attiva lo stesso MODEM_SETTLING globale usato durante il runtime.
Il parser normale resta rigoroso fuori da questa finestra.
BOOTING usa startBootstrap(): il primo AT viene inviato subito dopo questa breve
sincronizzazione, senza ulteriori pause. Le temporizzazioni sono configurate
in include/modem_config.h:
- bootstrap_at_timeout_ms = 1000: attesa massima per il singolo AT.
- bootstrap_retry_ms = 750: pausa dopo timeout o risposta assente/incompleta.
- bootstrap_error_retry_ms = 400: pausa dopo un risultato terminale negativo al solo AT in probing.
- bootstrap_timeout_ms = 60000: deadline complessiva di ogni ciclo di probing.

ERROR e CME ERROR al solo AT durante il probing indicano transitoriamente modem
non pronto (Debug NOT_READY), senza impostare un errore applicativo; il risultato
formale del comando rimane FAILED. Il retry avviene dopo 400 ms; con timeout o
risposta assente/incompleta resta a 750 ms. Dopo il probing la gestione degli
ERROR degli altri comandi resta invariata. Un timeout AT durante il probing non avvia
la sincronizzazione CFUN: in questa fase vengono inviati esclusivamente AT.
Se un tentativo attende tutta la risposta per 1 s, la pausa di 750 ms si aggiunge
a quel secondo; non vengono sovrapposti comandi pendenti.

QCRDY durante il probing o BOOTING interrompe la transazione e sospende il
bootstrap normale: si applicano quiet window globale di 2000 ms dall'ultimo
QCRDY e watchdog esclusivamente diagnostico a 15000 ms, descritti sotto.
CPIN READY e SMS DONE non accorciano ne prolungano questa quiet window.
Alla ripresa si svuotano RX e parser e si avvia la verifica controllata.
In assenza di QCRDY il probing normale conserva i tempi seguenti.
Solo il risultato terminale AT -> OK conclude il probing e
fa proseguire immediatamente con CMEE=2 e la normale sequenza SIM/configurazione.
Se trascorrono 60 s senza successo, bootstrapUnavailable() segnala Error,
passa a OFFLINE e applica il backoff progressivo, inizialmente 15 s.
Alla scadenza del backoff inizia un nuovo ciclo di probing con deadline propria.
Non vengono eseguiti CFUN/COPS/reset per tentare di ottenere la readiness.
Il ciclo applicativo e la ricezione UART continuano in tutte queste fasi.
La durata massima dell'ultimo AT viene limitata al tempo residuo della deadline.
La [verifica startup/GNSS](modem_startup_review.md) documenta ownership AT,
correlazione dei terminali, limiti del protocollo e test di regressione.

Appena AT è pronto viene letta CFUN nella normale sequenza già esistente.
Se CFUN è realmente 0/4 si invia CFUN=1 e si verifica; niente CFUN=0 all'avvio.
Questa lettura aggiuntiva permette di sopravvivere a un reset ESP32 avvenuto
mentre una procedura di ripristino aveva lasciato la radio disabilitata.

SIM_WAIT: CPIN? con attese progressive fra tentativi. CONFIGURING: CGDCONT?, verifica esatta contesto 1;
scrittura solo dopo lettura completata che non trova la configurazione corretta.
Verifica tramite rilettura dopo la scrittura anche se ERROR/timeout. CEREG=2 una volta
per sessione: ceregReportingConfigured_ viene confermato solo da OK e conservato nei
recovery software, come il profilo socket; CFUN=0 confermato apre una nuova sessione.
Uno stato CEREG gia registrato permette di saltare il set e passare a CGATT? senza
una seconda query CEREG immediata, senza dichiarare confermato un set mai eseguito.
NETWORK_WAIT: CEREG? ogni 5 s come fallback.
Una URC CEREG home/roaming valida aggiorna lo stato e risveglia la progressione
verso CGATT? nello stesso ciclo della task, senza attendere il polling successivo.
RX e state machine appartengono alla stessa task: nessun nuovo accesso concorrente
alla UART; un comando pendente viene comunque completato prima di inviarne altri.
stat=2 mantiene l'attesa; stat=3 -> CEER e verifica APN con attesa di 30 s.
PACKET_WAIT: CGATT?; se il servizio dati non è agganciato ricontrolla CEREG prima di riprovare.
DATA_OPEN: NETOPEN? -> se aperto non inviare NETOPEN; se chiuso CSOCKSETPN=1,1 una sola volta per sessione,
NETOPEN con attesa del risultato finale e della notifica asincrona. Anche ERROR lascia tempo
a un eventuale URC fino alla scadenza prevista. Il successo viene verificato tramite
cicli CEREG?/CGATT?/NETOPEN?, ogni 3 s, per una finestra di 30 s.
Il flag socketProfileAttempted_ impedisce ulteriori CSOCKSETPN anche se manca OK
o arriva ERROR; socketProfileConfigured_ distingue la conferma tramite OK o servizio dati verificato.
QCRDY interrompe subito il comando con esito FAILED (history INTERRUPTED),
ma la verifica controllata permette di proseguire senza duplicare la scrittura.
I flag persistono durante perdita rete/SIM, risincronizzazione e bootstrap software;
si azzerano all'avvio dell'applicazione o nella sequenza esplicita CFUN=0/1.
Un servizio gia aperto conferma un profilo utilizzabile senza alcuna scrittura.
Le aperture NETOPEN non confermate usano attese di 5, 10, 15 s (massimo 30 s).
Dopo quattro tentativi consecutivi senza servizio verificato, l'ultima lettura
NETOPEN?=0 porta a OFFLINE con errore data_open_exhausted: nessun ulteriore tentativo
automatico nel flusso normale; un nuovo QCRDY avvia comunque la verifica globale.
Una lettura finale NETOPEN?=1 valida invece il servizio e azzera il contatore.
ONLINE: controlli periodici ogni 20 s; dopo 3 fallimenti si torna allo stadio necessario.
Un solo timeout non avvia il ripristino radio.

La condizione "dati pronti" richiede MODEM_READY + SIM_READY + CEREG 1/5 + CGATT 1 +
NETOPEN? con stato 1. Modem/SIM/rete/aggancio dati/servizio dati/server restano distinti.
Un URC esplicito negativo invalida subito dati/server remoto; i timeout sono tollerati.
ONLINE è lo stadio del supervisore: dopo un URC negativo può restare ONLINE
durante i tre controlli, mentre isDataReady() è già false.

SIMCARD non spegne GNSS e, durante il ripristino, non cancella la successiva CFUN=1.
QCRDY interrompe anche CFUN: la sequenza riprende solo dopo settling e verifica controllata.

### Gestione QCRDY e formati CEREG osservati

Ogni QCRDY viene trattato come segnale globale di modem instabile:
interruzione immediata del comando, invalidazione dati/rete e sospensione MQTT/GNSS.
Non si conserva come valido il payload di una transazione interrotta, neppure
CGDCONT?; eventuali risultati tardivi sono ignorati durante MODEM_SETTLING.

La recovery puo iniziare solo dopo `QCRDY_QUIET_WINDOW_MS = 2000` millisecondi
dall'ULTIMO QCRDY. CPIN READY e SMS DONE sono solo diagnostica di reinizializzazione.
Il watchdog `QCRDY_SETTLING_TIMEOUT_MS = 15000` incrementa
`qcrdy_settling_timeouts` e stampa un warning ogni 15 s di episodio aperto:
non autorizza alcun AT se manca la quiet window.

La verifica usa AT, CPIN?, CEREG?, CGATT?, NETOPEN?. Ogni nuovo QCRDY la interrompe
immediatamente e ricomincia il settling. Se manca una risposta valida, l'episodio
resta aperto e la sola verifica controllata viene ritentata dopo 2000 ms,
rispettando sempre il silenzio dall'ultimo QCRDY. La rete normale e il backoff
MQTT non vengono eseguiti durante questo percorso.

Una verifica completa chiude la storm e riprende il requisito mancante: SIM,
configurazione incompleta, registrazione, attach o apertura dati. Se il servizio
e gia verificato torna DATA_READY. Una sequenza CFUN interrotta conserva
l'intenzione di riaccendere la radio qualora i dati non risultino gia pronti.
Le configurazioni precedentemente confermate non vengono riscritte solo per QCRDY.

Una storm comprende tutti gli eventi fino a una verifica completa. Solo il primo
richiede un incident con AT HISTORY; i successivi sono aggiornamenti compatti.
Alla fine viene stampato `QCRDY storm settled count=N duration_ms=...`.
Contatori e semantica diagnostica sono descritti in [logging.md](logging.md#qcrdy-storm-e-quiet-window-globale).
Nessuna causalita e attribuita al comando `last_at_before_qcrdy`.

Il parser accetta le forme osservate senza virgolette:
- URC: +CEREG: 1,A818,0131CA1F,7.
- Query: +CEREG: 2,1,A818,0131CA1F,7.
Supporta anche i campi quotati e TAC numerici a quattro cifre, per esempio 0001,
senza scambiare il TAC per lo stat della query.

## Analisi delle risposte e tempi di attesa

Il ricostruttore di righe conserva frammenti fra letture UART, delimita su CR/LF, ignora linee vuote,
scarta una linea corrotta/troppo lunga fino al delimitatore. Capacità 511 byte.
Eco del comando, risposta attesa, risultato finale esatto OK/ERROR/CME/CMS e URC sono separati.
CEREG distingue URC stat,TAC,CI,AcT e query n,stat,TAC,CI,AcT, con campi
di posizione quotati oppure non quotati come osservato sul firmware reale.
Gli URC non soddisfano l'interrogazione pendente.
Le risposte CGDCONT multiple vengono controllate tutte.
La transazione distingue risposta ricevuta (response_seen_), terminale ricevuto
(terminal_result_received_) e dato semanticamente valido (command_semantically_valid_).
Solo CGDCONT? può conservare al timeout il dato del contesto PDP 1 di tipo IP
correttamente parsato, anche senza OK. QCRDY, CPIN READY, SMS DONE e CEREG URC
restano eventi asincroni e non completano il comando. Un APN corretto evita
una nuova lettura o scrittura; un APN esplicitamente errato richiede correzione.
Contesti diversi, righe malformate, ERROR/CME e perdite UART non attivano questa
tolleranza. Il timeout resta registrato e il canale viene risincronizzato.
QCRDY interrompe immediatamente anche CGDCONT?: niente grace window o successo
parziale durante reset. La tolleranza al terminale mancante resta valida soltanto
per le normali query CGDCONT? non interrotte da QCRDY.
Le altre query mantengono i criteri precedenti; le scritture richiedono OK
oppure una query successiva di verifica, senza dedurre successo dagli URC.

L'esito esplicito CommandResult arriva alla state machine senza convertire
PARTIAL_SUCCESS in SUCCESS. Per CGDCONT? valgono queste condizioni:

| Esito | Condizione |
|---|---|
| SUCCESS | Dato valido del contesto richiesto e terminale OK |
| PARTIAL_SUCCESS | Dato valido, terminale assente alla deadline; il dato rimane utilizzabile |
| FAILED | Dato richiesto assente/non valido, ERROR/CME, oppure perdita UART |

Lo snapshot espone last_command_result, last_command e i tre flag diagnostici
last_response_received, last_terminal_result_received e last_command_semantically_valid.
last_command_qcrdy_seen indica QCRDY durante quella transazione.
last_cgdcont_result conserva l'ultimo esito CGDCONT? anche durante le successive
query di verifica; last_command_completed_ms è il tempo monotono di chiusura.
partial_success_count conta gli esiti parziali. Questa diagnostica è in RAM,
non persistente fra riavvii.

QCRDY durante un comando imposta command_qcrdy_seen_ e lo chiude subito come
INTERRUPTED nella history (CommandResult::failed). qcrdy_interrupt_count aumenta
una sola volta per la transazione interrotta. Gli OK tardivi non ne cambiano
l'esito; QCRDY a riposo incrementa solo il totale e il conteggio storm.
Non viene consumato il budget di retry normale per un'interruzione da reset.

Dati in ingresso non cancellati prima dei normali comandi. Svuotamento del buffer
alla prima sincronizzazione UART oppure dopo errori reali del driver.
Ogni comando ha un tempo massimo di attesa; nessuna attesa AT blocca il loop applicativo.
Dopo un timeout si continua l'analisi delle risposte, si attende almeno 2 s e 500 ms di quiete,
poi si richiede CFUN? con contenuto della risposta e OK prima di proseguire. Terminali tardivi
isolati non bastano alla sincronizzazione. Errori di sincronizzazione usano attese progressive fra tentativi;
dopo 3 si riparte da BOOTING senza reset radio.

AT non ha identificativo della transazione: risultati con prefisso identico arrivati oltre i
timeout massimi documentati restano intrinsecamente ambigui. Isolamento delle risposte tardive, verifica tramite rilettura
e attesa completa dell'URC NETOPEN riducono il rischio; validare i ritardi reali.

## Livelli progressivi di ripristino

1. Rete assente/ricerca: osservazione naturale almeno 120 s.
2. COPS=0 una volta; nuova osservazione per almeno 120 s dal completamento.
3. CEER -> CFUN=0 -> attesa 4 s -> CFUN=1 -> CFUN? -> SIM -> APN -> CEREG.
   Intervallo minimo 10 minuti fra tentativi di reset radio.
4. Spegnimento e riaccensione hardware: da implementare in futuro.

CGATT persistentemente 0 con rete registrata: osservazione almeno 180 s,
poi CEER e ripristino radio con il medesimo limite di 10 minuti.
Socket chiuso: ripristino locale NETOPEN con attese progressive fra tentativi, nessuna CFUN/COPS.
Connessione al server interrotta: responsabilità del futuro ConnectionManager, nessuna CFUN/COPS.
UART non rispondente: AT, attese progressive e sincronizzazione; non resettare alla cieca.
Attese fra tentativi: 10,10,20,20,40,40,80,80,160,160,300 s massimo.
Su richiesta dell'utente la base è stata ridotta da 30 a 10 s, mantenendo
il raddoppio ogni due fallimenti e il limite di 5 minuti.
Ciclo applicativo e analisi delle risposte restano attivi.

Contatori RAM: disconnessioni rete/server remoto, rifiuti registrazione, ripristini del modem e della radio,
fallimenti NETOPEN, timeout e errori nell'analisi delle risposte. Ultimo CEER e riferimenti temporali monotoni
uint32 in ms, non UTC. Nessuna scrittura continua NVS.

## Messaggi diagnostici

### LED RGB di stato

Il WS2812B della scheda viene pilotato su GPIO38 con Adafruit NeoPixel, già
presente nelle dipendenze. Solo il ciclo applicativo scrive il LED, leggendo
uno snapshot coerente del ModemManager ogni 100 ms. Il colore viene trasmesso
solo quando cambia; luminosità impostata a 128 su 255 (circa 50%).

| Colore | Condizione |
|---|---|
| Verde | data_service_ready: registrazione, aggancio e NETOPEN verificati |
| Rosso | data_service_ready falso: avvio, attese, errori, verifica QCRDY, recovery o servizio dati perso |

Il colore dipende esclusivamente da data_service_ready, gestito dal ModemManager:
il verde richiede registrazione HOME/ROAMING, CGATT=1 e NETOPEN?=1 verificati.
Il LED resta rosso fino al completamento dei controlli e torna rosso quando
il manager invalida il servizio dati. Rimane valida la tolleranza prevista
per singoli health check senza esito certo.
Il verde rappresenta il servizio dati del modem, non la connessione MQTT/backend.
Questo LED RGB è distinto dal LED NET del modem e non viene usato come ingresso
per determinare lo stato della rete.

Prove hardware: controllare rosso all'avvio e durante mancanza copertura,
verde dopo dati pronti; alla perdita del servizio dati deve tornare rosso
e al recupero verde, con luminosità al 50%.

La configurazione del logging si trova in platformio.ini, nella voce build_flags:

    -DAPP_LOG_LEVEL=0

Valori: 0=NORMAL (default), 1=DEBUG (una riga finale per AT), 2=TRACE (TX/RX e parser).
Ricompilare e caricare dopo la modifica. Le macro escluse non valutano gli argomenti.
Info, warning, error e incident restano attivi. La console ESP32 e separata dalla UART1.
Tag di progetto: APP, SYS, NET, MODEM, AT, MQTT, GNSS, I2C, INCIDENT.
Vedere [logging.md](logging.md) per summary, history RAM ed esempi aggiornati.

Il componente usa il logger ESP-IDF direttamente e configura i livelli per i
tag APP e MODEM: la configurazione Arduino CORE_DEBUG_LEVEL non deve nascondere
i messaggi del progetto. I messaggi interni delle librerie mantengono i propri criteri.
Nel framework installato CONFIG_LOG_MAXIMUM_LEVEL vale 1: le precedenti macro
ESP_LOGI/ESP_LOGW potevano quindi essere escluse dalla compilazione.
Il contatore dei controlli falliti viene aggiornato fuori dalle macro di log,
per mantenere il funzionamento della recovery indipendente dalla stampa.
Riferimento al filtraggio per tag nel logger ESP-IDF:
https://github.com/espressif/esp-idf/blob/v4.4.7/components/log/log.c

## Verifica e attività da completare

Compilazione: PlatformIO run, ambiente esp32-s3-devkitc-1.
Test su PC: powershell -NoProfile -ExecutionPolicy Bypass -File test/run_host_tests.ps1.
La [revisione di robustezza](modem_robustness_review.md) documenta bug riprodotti,
ciclo di vita one-shot, verifica della concorrenza, vie di uscita e copertura degli scenari degradati.
Il runner esegue le suite del manager e di robustezza con Debug sia spento sia acceso.
L'opzione vale solo per il processo di test; non modifica il criterio di sicurezza del sistema.
Test di frammentazione, overflow, URC intercalati, APN esatto, terminale perso,
sincronizzazione, NETOPEN OK/ERROR seguito da URC, interrogazioni periodiche, tre controlli periodici falliti, ordine
COPS/CFUN, rimozione SIM durante CFUN, server remoto e GNSS.
Non simulano le temporizzazioni elettriche, il pianificatore delle attività FreeRTOS
o il comportamento della parte radio.

Da completare: ConnectionManager TCP/MQTT con indirizzi del server e conferme reali; protobuf/TelemetryQueue
FIFO con identificativi, riferimenti temporali, nuovi tentativi e rimozione dopo la conferma del server; persistenza massiva su
partizione/LittleFS/buffer circolare, non NVS; decodifica posizione GNSS e sua validità temporale;
metriche persistenti con aggiornamenti raggruppati; profilo flash/PSRAM; futuro spegnimento e riaccensione
solo con controllo hardware verificato.
CAN, sensori e memoria locale in main.cpp rimangono punti d'integrazione, non acquisizione
telemetrica già implementata.

Prove richieste sull'hardware reale:
1. Avvio a freddo con modem lento, APN corretto: nessuna scrittura CGDCONT né CFUN=0;
   ONLINE con tre interrogazioni positive e backend_connected ancora false.
2. Contesto 1 errato/assente e APN corretto solo in un altro contesto: configurazione
   del solo contesto 1 e verifica tramite rilettura; secondo avvio senza riscrittura.
3. Rete assente prolungata e ritorno copertura: ciclo applicativo attivo, ordine
   osservazione/COPS/CFUN e intervallo minimo fra ripristini rispettati.
4. SIM assente/rimossa/reinserita: niente ripristino aggressivo; GNSS accessibile.
5. CGATT 0 persistente, NETOPEN ERROR/URC ritardato/socket già aperto:
   niente falso online o reset radio per il solo socket.
6. Connessione MQTT/server remoto interrotta con LTE funzionante: soli tentativi del client futuro.
7. Reset ESP32 durante CFUN=0 e riavvio modem spontaneo: ripresa con verifica tramite rilettura
   CFUN; radio non lasciata disabilitata.
8. GNSS senza copertura o posizione valida, UART frammentata/rumore, esecuzione di più giorni:
   assenza di blocchi fra attività, crescita memoria eccessiva e raffiche di riavvii o messaggi diagnostici.
