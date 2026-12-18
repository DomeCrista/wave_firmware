# MQTT nativo SIM7670G

## Integrazione e limiti della verifica

`ModemManager` contiene gia la macchina LTE e il canale AT serializzato: non esistono
classi separate chiamate NetworkStateMachine/AtChannel. Rimane l'unico owner UART1.
`MqttService` gira sulla stessa ModemTask; `MqttPublisher` condivide soltanto la coda RAM
e uno snapshot protetto. Il loop applicativo produce un envelope v4 ogni secondo anche offline.
Non sono stati cambiati schema o file generati protobuf. CAN, sensori e producer radio
non erano presenti: l'envelope contiene identita, sequenza, boot id, tempo e snapshot GNSS.
L'API `publisher().radio(config, bytes, length, uptime)` e pronta per il producer diagnostico.

Firmware di riferimento richiesto: SIM7670G-MNGV,
2374B01SIM767XM5A_M_CUS_WEIXUE / SIM767XM5_B01V01_241209.
Non e stata caricata questa build sul dispositivo e non e stata verificata una sessione reale.
Non viene eseguito capability probing runtime. `AT+CMQTTACCQ=?` e valido e supportato
dal SIM7670G, ma non e necessario nello startup; non viene considerato causa di QCRDY.
Al passaggio a network_ready, MQTT attende 2000 ms prima del flow operativo.
L'attesa non blocca rete o GNSS; se la rete viene persa, viene annullata e riparte
integralmente alla successiva disponibilita della rete.

**Requisito ancora da verificare sul modem: Will retain=true.**
Il manuale SIM767XX v1.02, sezioni 16.2.7 e 16.2.15, documenta la Will con
topic, payload e QoS ma non espone un flag retain per la Will. Non e stato inventato
un quarto parametro: `offline` e configurato a QoS1, ma il retain della Will non e
garantito. `will_retain_verified=false` e il log di avvio rendono visibile il limite.
Lo status `online` e pubblicato esplicitamente con retain=true e QoS1.
Il retain del publish non dimostra il retain della Will. Per completare questo requisito
occorre una specifica dell'estensione supportata dal firmware, oppure verificarne il
comportamento reale con una disconnessione e un nuovo subscriber dopo l'evento.

Fonti primarie SIMCom (copie distribuite dai fornitori della scheda/modulo):

- [SIM767XX AT v1.02, capitolo MQTT](https://download.mikroe.com/documents/datasheets/SIM767xx_Series_AT_command_manual_v1.02.pdf)
- [A76XX AT v1.09, capitolo MQTT](https://files.waveshare.com/wiki/A7670E-Cat-1-GNSS-HAT/A76XX_Series_AT_Command_Manual_V1.09.pdf)
- [SIM7672X/SIM7652X MQTT application note](https://files.waveshare.com/wiki/ESP32-S3-SIM7670G-4G/SIM7672X_SIM7652X_Series_MQTT%28S%29_Application_Note_V1.00.pdf)

## Stati, priorita e flow

Stati: DISABLED, WAITING_NETWORK, STARTING, ACQUIRING_CLIENT, CONNECTING,
CONNECTED, RECONNECT_WAIT, STOPPING, ERROR.

Prerequisito: stato modem online (DATI PRONTI), SIM/modem pronti, CEREG 1/5,
CGATT verificato 1, NETOPEN verificato 1 e nessuna verifica QCRDY pendente.
Un canale AT temporaneamente occupato/quarantinato non e una perdita LTE.
La task esegue prima le operazioni di rete dovute, poi MQTT, infine GNSS.
Non interrompe una transazione UART gia iniziata per inserirne un'altra.
Le pause fra publish lasciano spazio alle query GNSS periodiche.

Il flow e implementato in `src/mqtt_service.cpp`:

1. Attende 2000 ms di rete pronta senza bloccare la task, poi disabilita echo con ATE0.
2. Pulisce un'eventuale sessione del client 0 con DISC, REL, STOP.
3. Avvia il servizio e acquisisce il client TCP senza TLS.
4. Imposta versione 4 (MQTT 3.1.1), disabilita il controllo UTF8 per i payload
   binari e imposta il timeout operativo a 20 secondi.
5. Carica topic e payload della Will tramite prompt, quindi connette al broker configurato.
6. Pubblica subito online retained; solo dopo questo drena la coda.
7. Ogni publish carica topic, payload binario e invia il comando PUB con QoS/retain.

Per START, STOP, CONNECT, DISC e PUB si attendono terminale e risultato asincrono,
in qualunque ordine. Il solo OK non conclude l'operazione. Le URC di un altro client
o di un altro comando non completano la transazione corrente. CONNLOST e NONET
invalidano MQTT; tutte le righe CMQTT sono sottratte al matching rete/GNSS.
Gli errori specifici prima di ERROR vengono conservati per la diagnostica.

## Reconnect, coda e consegna

Backoff dopo fallimenti consecutivi: 0, 2000, 5000, 10000, poi 30000 ms.
La connessione riuscita azzera il backoff. La pulizia MQTT precede ogni nuovo tentativo;
la pausa richiesta e il tempo prima della pulizia, non una garanzia di connessione
entro quel tempo. I timeout del modem/cleanup possono aggiungere attesa.
Un timeout UART impone anche due secondi di quarantena del canale, senza CFUN,
sync LTE o escalation. Nessun fallimento MQTT richiama la recovery della rete.

La coda contiene al massimo 200 messaggi pendenti, incluso il messaggio in trasmissione
finche resta in coda. Ogni elemento ha topic, bytes, lunghezza, QoS, retain, uptime
di creazione e id interno. RAM heap dimensionata al payload; nessuna persistenza.
Si serializza prima dell'inserimento: il backlog riusa esattamente gli stessi bytes.
Il publisher conserva una copia del messaggio in volo; DROP OLDEST puo rimuovere anche
la sua entry, ma la relativa conferma non elimina mai un messaggio successivo.
Memoria massima teorica circa 265 KB per 200 envelope massimi; i messaggi ordinari
del producer attuale sono molto piu piccoli. Se l'heap non basta, enqueue restituisce
false e incrementa `mqtt_queue_rejected`; il producer continua senza attendere la rete.

La coda e FIFO con DROP OLDEST e contatore/log dei drop. Telemetry QoS0/non-retained,
radio QoS1/non-retained, status QoS1/retained. Il messaggio esce dalla coda soltanto
dopo il risultato PUB positivo. Il limite e dieci messaggi/s al massimo, con almeno
100 ms dopo ogni publish completato; la UART puo ridurre ulteriormente il ritmo.
Non e garantita consegna esattamente una volta: un timeout dopo consegna effettiva
puo causare un duplicato, anche per la telemetry ritentata a QoS0. Boot id e sequenza
gia presenti permettono deduplicazione lato backend.

## Casi di errore

| Caso | Comportamento |
| --- | --- |
| Broker irraggiungibile | Errore MQTT e backoff, LTE invariato. |
| DNS failure | Conserva codice modem (25), cleanup MQTT e retry. |
| Connect timeout | Deadline 130 s; conserva coda, quarantena UART e retry MQTT. |
| Disconnect spontaneo | CONNLOST, conteggio disconnect e reconnect. |
| Publish timeout/failure | Non conferma la entry, conserva bytes e ritenta dopo reconnect. |
| LTE persa durante connessione | Invalidazione dai cambi rete esistenti; WAITING_NETWORK. |
| NETOPEN perso | NETWORK CLOSED/NETCLOSE o verifica NETOPEN negativa invalidano MQTT. |
| QCRDY da CONNECTED | Sessione non valida; verifica rete esistente e nuova sessione. |
| QCRDY durante CONNECT | Un successivo risultato positivo non rende valida la sessione. |
| QCRDY durante PUB | Nessuna rimozione dalla coda, anche se segue un risultato positivo. |
| Reboot ESP32, modem acceso | Coda RAM persa; cleanup MQTT prima del nuovo client. |
| Sessione modem gia presente | DISC/REL/STOP prima di START, senza reset modem. |
| Acquire stale/client gia usato | Fallisce acquire, cleanup e nuovo tentativo con backoff. |
| Queue piena | DROP OLDEST, contatore e log; copia in volo protetta. |
| Protobuf con 0x00 | Trasmissione UART per lunghezza, nessun JSON/base64/terminatore. |

I timeout di input prompt e il ritorno al command mode richiedono anche verifica sul
firmware reale: il parser supporta il prompt senza CR/LF, la scadenza e la quarantena,
ma non assume un comando di escape non documentato per uscire dall'input binario.
La perdita di rete viene riconosciuta tramite le notifiche/verifiche gia presenti;
non e stato modificato il periodo dei controlli LTE (dieci minuti).

## Verifica

Build: `pio run`. Test: `powershell -ExecutionPolicy Bypass -File test/run_host_tests.ps1`.
I test host coprono parser condiviso, ordine OK/URC, client errato, timeout isolati,
QCRDY durante connect/publish, perdita rete, bytes NUL/0x1a/0xff/CRLF, congelamento
protobuf, backoff, stabilizzazione/annullamento/wrap del clock, assenza di probe,
rete/GNSS durante l'attesa, queue piena, ACK dopo drop e concorrenza.
Non sostituiscono un collaudo hardware di rete e firmware.

Per il collaudo HiveMQ usare un client MQTT desktop o mosquitto_sub sul PC;
nessuna subscription viene aggiunta al firmware. Sostituire DEVICE con il deviceId nel log:

```powershell
mosquitto_sub -h broker.hivemq.com -p 1883 -V mqttv311 -q 1 -v -t 'wavecar/v1/devices/DEVICE/status'
mosquitto_sub -h broker.hivemq.com -p 1883 -V mqttv311 -q 0 -t 'wavecar/v1/devices/DEVICE/telemetry' -F '%x'
```

1. Caricare il firmware, osservare DATI PRONTI e i log di stabilizzazione a 2000 ms;
   verificare che nessun comando CMQTT preceda la fine dell'attesa, poi CONNECTED e online.
2. Aprire un secondo subscriber status dopo la connessione: deve ricevere online retained.
3. Verificare i payload con un decoder protobuf del progetto: schema_version=4,
   device_id corretto e sequenze crescenti. L'output esadecimale mantiene visibili i NUL.
4. Togliere copertura con un metodo di laboratorio adeguato: WAITING_NETWORK,
   coda crescente; al ripristino drenaggio senza alterare uptime/GPS dei messaggi vecchi.
5. Attendere oltre 200 campioni offline: verificare DROP OLDEST e summary dei drop.
6. Per errore DNS/broker usare temporaneamente una configurazione di test nel sorgente;
   verificare errori/backoff e nessun incremento recovery/radio restart per solo MQTT.
7. Riavviare solo ESP32 mantenendo il modem alimentato: verificare cleanup della sessione.
8. Interrompere bruscamente il collegamento modem senza inviare DISC: il subscriber gia
   collegato deve ricevere offline dopo il rilevamento broker. Aprire poi un nuovo
   subscriber per verificare separatamente se offline e retained sul firmware reale.
9. Iniettare QCRDY nel replay host nei diversi punti oppure osservare eventi reali nel log;
   verificare che il flusso LTE esistente riconfermi DATI PRONTI prima del nuovo MQTT.

Esempi di log (valori illustrativi):

```text
MQTT: network ready, stabilization 2000 ms
MQTT: stabilization complete, starting CMQTT flow
MQTT: WAITING_NETWORK -> STARTING
MQTT: STARTING -> STOPPING
MQTT: STOPPING -> STARTING
MQTT: STARTING -> ACQUIRING_CLIENT
MQTT: ACQUIRING_CLIENT -> CONNECTING
MQTT: CONNECTING -> CONNECTED
MQTT: CONNECTED -> RECONNECT_WAIT
mqtt_last_error=25 mqtt_reconnect_delay_ms=2000
mqtt_queue_dropped=1 (DROP OLDEST)
MQTT: state=CONNECTED connected=1 queue=12 published=234 failed=2 dropped=1 reconnects=2
```

Le metriche complete `mqtt_connect_attempts`, `mqtt_connect_successes`, `mqtt_disconnects`,
`mqtt_publish_successes`, `mqtt_publish_failures`, `mqtt_queue_size`, `mqtt_queue_dropped`,
`mqtt_queue_rejected`, `mqtt_last_error` e `mqtt_reconnect_delay_ms` sono disponibili via
`ModemManager::mqttSnapshot()`. La sezione MQTT del summary SYS a 60 secondi sostituisce
il vecchio blocco MQTT autonomo. Vedere [logging.md](logging.md) per livelli, metriche e incident.
