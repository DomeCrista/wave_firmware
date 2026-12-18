# CAN e Driving sotto carico — Peugeot 208, 1 novembre 2026

> Configurazione corrente: INT su **GPIO9**, costante unica e diagnostico
> `can-int-diagnostic`. Vedere [migrazione GPIO9 e analisi stack](can_int_gpio9_stack.md).
> I riferimenti GPIO8 nelle prove precedenti sono storici.

## Evidenza disponibile

Boot ID `15947372611156704459`, riepilogo seriale fornito dall'utente a circa
480 s. Non sono presenti nel workspace i frame sorgente di questo boot:
l'analisi usa i suoi contatori/log e prove sintetiche temporizzate, non un
replay integrale del percorso. Restano disponibili le regressioni DBC dei due
viaggi precedenti.

| Stadio | Dato osservato | Significato |
|---|---|---|
| MCP2515 | 426834 RX, 76 ID, 40930 overflow | Frame consegnati al software; osservazioni di flag overflow sticky, non numero esatto di frame persi |
| SPI/store | read_errors=0, capacity_rejected_frames=0 | Nessuna intestazione impossibile rilevata, nessun rifiuto per capacità cache |
| Scheduling RX | cycle_max=1969 us, service_max=861 us, forced_blocks=0 | Il vecchio ritardo forzato anti-starvation non spiega gli overflow di questo boot |
| IRQ | 296061 ISR, 194169 unbacked, 187886 polled_rx | Molto lavoro servito senza un risveglio GPIO qualificato |
| Ingresso Driving | 192432 ricevuti, high=256, drops=274 | 274 osservazioni selezionate scartate dalla coda DRAM; circa 0,142% degli ingressi osservati |
| Consumer | latency_max=792518 us, fairness_blocks=19746 | Stalli del consumer sufficienti a esaurire ~0,64 s di capacità a 401 ingressi/s |
| Evidenze | evidence_loss=59963 | Vecchio contatore misto di finestre perse e riferimenti non più leggibili, non 59963 frame CAN persi |
| Trasporto eventi | event_high=481, byte_high=311948, event_drops=24857 | Saturazione in pacchetti; il limite byte di 512 KiB non era raggiunto |
| MQTT normale | queue=0, dropped=0, published=1389 | Coda normale distinta da quella Driving; non contraddice le perdite eventi |

Le righe `type=... detected=...` sommano **66 eventi qualificati**. I 3145
`rejected` sono candidati respinti dalle FSM. `finish()` non li invia al sink;
il bridge ignora anche le notifiche di evento attivo non finalizzato. Non è
stata trovata una pubblicazione ripetitiva di candidati non qualificati e non
sono state cambiate soglie, filtri o le 23 categorie per ridurre artificialmente
il numero di eventi. Per valutare i falsi positivi dei 66 eventi servono i frame.

## Overflow MCP2515 e percorso RX

Riferimento primario: [Microchip DS20001801J, sezioni 4, 6 e 12](https://ww1.microchip.com/downloads/en/DeviceDoc/MCP2515-Stand-Alone-CAN-Controller-with-SPI-20001801J.pdf).
RX0OVR/RX1OVR sono bit latched, cancellati dal MCU. Il contatore incrementa
una volta per ciascun bit osservato prima del clear selettivo. Più perdite
possono coalescere nello stesso bit; due bit non vanno convertiti automaticamente
in due frame distinti persi. Non si ricava una percentuale esatta di perdita
dividendo 40930 per rx_total. In questo boot `EFLG_seen=0x40` identifica RX0OVR,
senza evidenza cumulativa RX1OVR.

`ERRIF` è un aggregato degli errori EFLG, inclusi gli overflow: 39809
`error_interrupts` non significano altrettanti errori CRC. `CANINTF=0x80` è
MERRF sticky; non genera INT quando CANINTE=0x23. Indica un errore messaggio
osservato in precedenza, non il suo numero o l'istante. LISTEN_ONLY non invia
ACK/error frame e può ricevere anche messaggi non validi; `read_errors=0`
controlla le letture software, non certifica l'integrità fisica del bus.

Circa 889 frame/s medi non escludono burst molto più ravvicinati. A 500 kbit/s
un normale frame dati occupa alcune centinaia di microsecondi; due buffer non
coprono necessariamente un'attesa di un tick da 1 ms. La vecchia gestione
mascherava GPIO8 dopo ogni callback. Con un risveglio senza flag lasciava il
recupero al polling da un tick; un arrivo durante questa finestra poteva
riempire entrambi i buffer prima del poll successivo.

`unbacked` significa che il task non ha osservato una sorgente abilitata, non
prova un disturbo elettrico per ogni callback. ISR su core 1 e SPI su core 0
possono osservare istanti diversi: un edge reale può essere già stato servito
dal polling prima di qualificare la notifica. Il nuovo raw log mostra pending
GPIO reali e nessun disaccordo stabile API/raw. La sorgente dei transitori
GPIO8 discussa nelle prove precedenti non è dichiarata risolta da questa patch.

Modifiche applicate:

1. Header e payload READ RX BUFFER con `transferBytes`, mantenendo DLC/RTR,
   std/extended e clear automatico del solo RXnIF al rilascio CS.
2. Letture sequenziali CANSTAT/CANCTRL e CANINTE/CANINTF/EFLG: meno acquisizioni
   HAL/SPI e meno transazioni separate.
3. Rilascio di entrambi i buffer, nel precedente ordine RX0/RX1, prima dei lock
   del raw store, della copia nella coda Driving e del clear errori/overflow.
   Timestamp presi alla fine della lettura hardware, non dopo le copie software.
4. Recupero adattivo tramite **un timer one-shot ESP da 250 us**: soltanto se
   il bus ha consegnato frame negli ultimi 100 ms e c'è recovery IRQ o RX visto
   senza notifica GPIO. Il callback del servizio ESP esistente notifica CanRx:
   nessuna SPI, UART o elaborazione nel callback, nessun nuovo task applicativo.
5. Timer fermato quando arriva un IRQ valido o non serve più; sul bus quieto
   rimane il polling originale di almeno un tick. Se creazione/armamento
   falliscono, il fallback a tick resta operativo e il fallimento è contato.
6. Notifiche timer e GPIO distinte: un risveglio timer non è contato come ISR
   o IRQ spurio. Poll senza GPIO include ora anche i controlli adattivi;
   `recovery_timer_calls` espone separatamente le callback timer.

Restano batch limitati, budget READY 4 ms/32 turni, pausa realmente bloccante
di 2 tick e osservatore IDLE0. Nessun aumento del watchdog. La guardia non può
prevedere il primo burst dopo avvio/silenzio con INT completamente perso:
prima di osservare traffico può ancora intervenire il tick ordinario. Il test
include questo caso e ne lascia visibili le perdite, anziché garantire lossless.

Nuove metriche: `rx0_overflow_observations`, `rx1_overflow_observations`,
`hardware_drain_max_us` (tempo di rilascio hardware dopo la lettura dei flag,
non latenza dall'arrivo sul bus), `recovery_checks_armed`,
`recovery_timer_calls`, `recovery_timer_failures`. Più armamenti che callback
sono normali: un IRQ reale può cancellare il timer prima della scadenza.

## Driving: tre perdite diverse

### Ingresso: 274 drop

La coda selezionata rimane **256 osservazioni DRAM, DROP NEWEST**. Gli ID della
cache CAN e gli ID analitici restano invariati. A ~401 osservazioni/s contiene
~638 ms medi; la latenza osservata di ~793 ms è compatibile con la sua
saturazione. La causa software riproducibile è lavoro consumer lungo:
preparazione di ogni finestra mediante scansioni dei due storici completi,
planning Protobuf e pause cooperative durante tali scansioni. Anche decine
di righe sincrone di diagnostica sul task consumer aggravavano i picchi.

Ora i limiti temporali delle finestre si trovano con ricerca binaria, non con
scansioni dal più vecchio elemento disponibile. Se l'ingresso supera 64
osservazioni si dà precedenza al consumer; l'attesa finale scende da 5 a 1
tick soltanto quando è già presente backlog. Il controllo drop/occupazione
non copia più tutta la struttura per-ID a ogni frame. L'available mask viene
calcolata alla cadenza contesto, conservando l'elaborazione FSM per ogni
osservazione. Dettagli per-ID e per-categoria restano in TRACE (livello 2);
riepilogo e contatori di perdita restano visibili ai livelli ordinari.

### Storico: 59963 evidence_loss

Il vecchio cursore iniziava dal principio del ring, includendo dati anteriori
alla finestra richiesta. Prima di raggiungere i dati utili poteva scandire
migliaia di elementi; dopo un rallentamento, ogni indice non più leggibile
incrementava `evidence_loss`, anche se esterno all'intervallo richiesto.
Gli indici dei chunk avanzavano inoltre prima dell'ammissione e gli errori di
enqueue venivano ignorati per le evidenze: possibili buchi e lavoro sprecato.

Ora gli indici coprono soltanto il range richiesto; un chunk avanza solo dopo
ammissione. In caso di pressione si riprova con gli stessi dati/indice, senza
conteggiare una coda piena come migliaia di nuovi drop. Nel profilo predefinito
l'evidenza selezionata viene congelata in ciascuna finestra PSRAM: il rollover
del ring durante un outage non la invalida.

Le dimensioni degli storici restano 3200 campioni e 32768 source frame; 24
finestre restano il limite. Il runtime passa da 3915400 a **4112112 byte**,
sempre sotto il limite statico di 4 MiB. I ~196,7 KB aggiuntivi sono copie
immutabili dell'evidenza selezionata, non un aumento della coda d'ingresso o
del trasporto. Finestre eccedenti producono, quando possibile, un riepilogo
compatto marcato incompleto; `windows_lost` e `summary_not_admitted` rendono
visibili rispettivamente la cattura persa e il riepilogo non ammesso.

### MQTT eventi: 24857 event_drops

Una finestra di circa 10..12 s, a ~400 source frame/s e contesto 10 Hz,
richiedeva centinaia di pacchetti: fino a un context sample ricco per chunk,
più un pacchetto ogni 20 source frame. Le perdite e i 230 pacchetti ancora
accodati implicano oltre 25000 pacchetti generati, contro 1389 pubblicazioni
totali in 480 s (~2,89/s; ultimo minuto ~3,35/s). Gli eventi condividono il
publisher con la telemetria, con scheduling 2 eventi / 1 normale.

Il log spiega la capacità: circa 143..167 ms per un evento da 436..708 byte e
266..290 ms per v5 da ~1858 byte, più pacing da 100 ms e scheduling condiviso
con GNSS/AT. Non sono state aumentate le dimensioni delle code o accelerato
indiscriminatamente il modem per tentare di smaltire questa sovrapproduzione.

Profilo di cattura predefinito:

- **Massimo 8 campioni contesto e 40 source frame per evento**, selezionati
  uniformemente nel range temporale disponibile, inclusi gli estremi.
  Non è garantito che ogni ID compaia nel sottoinsieme raw: prima/dopo e maschera
  dei segnali nel riepilogo rimangono disponibili. Non è una cattura forense completa.
- Massimo **11 chunk per evento** con i limiti wire attuali: 1 riepilogo,
  fino a 8 context chunk e 2 raw chunk. Per 66 eventi: al massimo 726 chunk,
  circa 1,51/s; più v5 a 1/s resta sotto la media complessiva osservata, prima
  di health/status e variazioni rete. È un budget, non garanzia di banda futura.
- Con almeno 64 pacchetti già in coda, le nuove finestre privilegiano il solo
  riepilogo. Un'evidenza bloccata non impedisce ad altre finestre di usare la
  riserva riepiloghi. FIFO dei pacchetti ammessi e ordine dei chunk preservati.
- Ogni riduzione espone `ContextTruncated` / `RawEvidenceTruncated`; i
  conteggi `expected_*` descrivono il sottoinsieme realmente pianificato.
  `context_omitted` e `source_omitted` espongono le omissioni intenzionali:
  non si rinominano omissioni come acquisizione completa.
- Cattura completa selezionabile con `-DDRIVING_FULL_EVIDENCE=1`, con i vincoli
  finiti degli storici e del trasporto espliciti. I test mantengono anche la
  cattura completa precedente (111 context + 551 raw, 85 chunk per evento).
  Non è il profilo adatto a un trasporto da ~3 publish/s per questo percorso.
- `DRIVING_CONTEXT_EVIDENCE_LIMIT` e `DRIVING_SOURCE_EVIDENCE_LIMIT` permettono
  di configurare i limiti positivi; il limite statico 4 MiB impedisce build con
  un runtime troppo grande. Il configuration_hash include profilo di cattura,
  limiti e soglia pressione; soglie/FSM/decoder non cambiano.

La coda trasporto rimane **512 pacchetti / 512 KiB di payload allocati PSRAM**,
con riserva **32 pacchetti / 35328 byte** per riepiloghi e payload massimo
1100 byte. La coda normale resta 200 messaggi. Tutto rimane volatile: un reboot
perde eventi attivi, finestre e pacchetti in RAM/PSRAM. QoS0 rimane best-effort.

Non cambia `DrivingEventBatch` schema v1/revision 2, né il topic. Il backend
deve continuare a separare `delivery_complete` da `evidence_complete`: ricevere
tutti i chunk pianificati **non** rende completa una cattura con flag di
troncamento, nemmeno quando chunk_count=1. Si veda il contratto backend.

I nuovi contatori distinguono `windows_lost`, `context_expired`,
`source_expired`, `context_omitted`, `source_omitted`, `transport_deferrals`,
`summary_not_admitted`, `chunks_enqueued`, `event_enqueued`, `event_confirmed`,
`enqueue_hz` e `confirmed_hz`. I vecchi aggregati restano compatibili; per
confrontare perdite usare componenti e unità, non sommarli tutti come frame CAN.

In modalità full, `context_expired`/`source_expired` contano il riferimento non
leggibile che fa abbandonare una finestra; non stimano tutti i campioni mancanti
della finestra abbandonata. I chunk pubblicizzati e non arrivati la rendono
incompleta sul backend. Nel profilo bounded i dati selezionati sono congelati.

## can_age_ms

La semantica originale è corretta e viene mantenuta: tempo di completamento
modem meno `last_seen_uptime_ms` del **più vecchio ID incluso nella parte v5**.
La cache conserva anche ID visti una volta; basta uno di questi per far crescere
il massimo mentre altri ID sono freschi e MQTT non ha backlog. Nel log a
481106 ms, can_age=453219 implica una sorgente vista a ~27887 ms.

Non vengono rimossi i vecchi ID per rendere bello il numero. Sono aggiunti
nel log `queue_age_ms`, `can_age_valid` e `can_source_age_ms`: separano attesa
MQTT, presenza di CAN nella pubblicazione e anzianità dei dati già all'enqueue.
Per Driving non c'è un timestamp CAN globale applicabile: valid=0 e age=0 non
significano un frame CAN freschissimo. La telemetria wire v5 resta invariata.

## Test e verifiche fisiche

Il modello temporizzato usa 76 ID, burst di 4 frame da 8 byte separati da
250 us ogni 4,5 ms (~889 frame/s), costo SPI esplicito di 1 us/byte più
4 us/chiamata HAL. Sono ipotesi del modello, non tempi misurati sull'ESP32.

| Caso, tick reale modellato 1 ms | Offerti | Consegnati | Persi modello | Flag overflow osservati |
|---|---|---|---|---|
| IRQ regolare | 892 | 892 | 0 | 0 |
| INT perso, bus noto + guardia adattiva | 892 | 892 | 0 | 0 |
| Storm + guardia adattiva | 892 | 892 | 0 | 0 |
| Stesso SPI ottimizzato, precedente recovery a tick | 892 | 675 | 217 | 131 |
| INT perso, primo burst su bus prima sconosciuto | 892 | 890 | 2 | 1 |

Altri test: overflow multipli coalescenti in un singolo flag; creazione e
armamento timer falliti con fallback vivo; disattivazione guardia dopo 100 ms
di inattività; quiete/storm/starvation e IDLE0; tick 1/10 ms e IRQ/log on/off;
buffer pieno a 480 pacchetti, riserva riepiloghi, retry senza avanzare chunk;
rollover di entrambi gli storici durante outage con evidenze congelate;
contesti limitati/compact, candidati respinti locali, full capture;
v5 con can_age oltre 400000 ms e coda appena creata, senza modificare i dati.

Sul dispositivo, dopo installazione a cura dell'utente, registrare un nuovo
boot almeno 10 minuti. Confrontare **incrementi** dei contatori, non watermark
cumulativi di un boot vecchio. Attesi: forte riduzione degli overflow, drain
hardware nell'ordine delle decine di us se il bus/SPI lo consentono, latenza
Driving sotto la capacità temporale della coda, enqueue eventi vicino al
consumo, deferrals senza avanzamenti di chunk, zero summary_not_admitted e
source/context expired nel profilo bounded. Le omissioni intenzionali devono
restare visibili. IDLE0 deve avanzare e recovery_timer_failures restare zero.

Non si promette zero perdite fisiche: verificare latenza del servizio timer,
burst più fitti, transitori GPIO8, quarzo/timing, MERRF, alimentazione/SPI e bus
con cattura di riferimento o contatori di sequenza esterni. Nessuna misura
sul dispositivo, flash, erase o modifica alle partizioni è stata eseguita.

## Risultati e riproduzione

Build PlatformIO **SUCCESS**, suite host completa **exit 0**, `git diff --check`
superato. Anche i 10 test del logger seriale passano. La matrice comprende tick
1/10 ms, IRQ/log on/off e i nuovi casi descritti sopra. In aggiunta passano
offline/retry, saturazione delle due code MQTT, memoria/allocazioni, rollover,
riavvio volatile, modem, GNSS, I2C, LED e diagnostica.
Le regressioni dei viaggi precedenti confrontano 756 frame / 1210 valori DBC;
non sono un replay del nuovo boot né una verifica fisica delle sue 66 rilevazioni.

Artefatto: `.pio/drive_loss_verified/esp32-s3-devkitc-1/firmware.bin`,
**420080 byte**, SHA256
`b044b42571696c99bd6cec599fa0f603c7bce2a2fb4786902e5e30ef49d8d16f`.
RAM statica **211256/327680 byte, 64,5%**; programma
**419717/3342336 byte, 12,6%**. Le sei partizioni generate coincidono con
quelle originali. Log: `.pio/drive_loss_build.log`,
`.pio/drive_loss_host_final.log`, `.pio/drive_loss_serial_tests.log`.

```powershell
$env:PLATFORMIO_CORE_DIR = (Resolve-Path .pio/pio-core).Path
$env:PLATFORMIO_BUILD_DIR = Join-Path (Get-Location) '.pio/drive_loss_verified'
$env:PLATFORMIO_SETTING_ENABLE_TELEMETRY = 'no'
& "$env:USERPROFILE/.platformio/penv/Scripts/python.exe" -m platformio run -e esp32-s3-devkitc-1
powershell -NoProfile -ExecutionPolicy Bypass -File test/run_host_tests.ps1
python -B -m unittest discover -s test -p test_serial_logger.py -v
```

File di questo intervento: `src/mcp2515_spi_test.cpp` e relativo header;
`src/driving_runtime.cpp`, `include/driving_acquisition.h`;
`src/mqtt_publisher.cpp` e relativo header, `src/mqtt_service.cpp`;
`test/mcp2515_service_test.cpp`, `test/can_host/SPI.h`,
`test/can_host/esp_timer.h`, `test/can_host/freertos/task.h`,
`test/driving_runtime_test.cpp`, `test/can_telemetry_test.cpp`;
questo documento, `docs/driving_analytics.md`,
`docs/driving_backend_contract.md`, `PROJECT_CONTEXT_FOR_CHATGPT.md`.
Le modifiche già presenti dai precedenti interventi sono state preservate.
