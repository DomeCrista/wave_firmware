# CanRx: correzione starvation IDLE0, 31 ottobre 2026

> Aggiornamento successivo: gestione one-shot e qualificazione IRQ, recupero
> tramite polling e diagnostica GPIO/CANINTE in
> [can_interrupt_storm.md](can_interrupt_storm.md). I budget e l'osservatore
> IDLE0 descritti qui restano attivi. LOW senza flag è un'anomalia osservata,
> non una prova sufficiente dell'origine elettrica del problema.

## Causa software identificata

Il ciclo precedente aveva una pausa esplicita soltanto quando `serviceRx()`
esauriva tutti i 32 passaggi e restituiva `true`. Negli altri casi tornava
direttamente a `ulTaskNotifyTake(pdTRUE, rx_poll_ticks)`.

Il parametro timeout non impone una sospensione: se il valore della notifica
è già diverso da zero, la funzione consuma la notifica e ritorna immediatamente.
Con notifiche sempre pronte e batch brevi, `CanRx` a priorità 3 resta READY per
un tempo indefinito; `IDLE0` a priorità 0 può non essere eseguito. Accade anche
senza frame validi: IRQ spurie, notifiche estranee o errori controller possono
generare risvegli senza esaurire il batch. `pdTRUE` azzera le notifiche presenti,
ma non impedisce che ne arrivino altre durante il drenaggio.

Riferimenti: [FreeRTOS, ulTaskNotifyTake](https://www.freertos.org/Documentation/02-Kernel/04-API-references/05-Direct-to-task-notifications/03-ulTaskNotifyTake),
[ESP-IDF, idle hook](https://docs.espressif.com/projects/esp-idf/en/v4.4.6/esp32/api-reference/system/freertos_additions.html).

La riproduzione host esegue il vecchio percorso con notifiche continuamente
disponibili: zero frame e zero occasioni di idle, mentre il tempo SPI avanza.
Questo dimostra il difetto di scheduling; il solo log originale non dimostra
se le notifiche fisiche derivino da disturbi GPIO, ERRIF o altra origine. La
nuova diagnostica serve proprio a distinguerle. INT inizialmente HIGH non
dimostra che la linea resti priva di interrupt durante il funzionamento.

Il pacchetto SDK effettivamente usato (`esp32s3/qio_opi/include/sdkconfig.h`)
configura tick a 1000 Hz, TWDT abilitato, panic abilitato, timeout 5 s e controllo
IDLE0. Questi valori non sono stati cambiati. I circa 10,25 s misurati fra boot
e reboot non vengono usati per tarare la correzione e non vanno confusi con il
solo timeout configurato: includono le altre fasi del ciclo di avvio/panic.

## Percorsi analizzati e correzione

| Percorso | Prima | Ora |
|---|---|---|
| Nessuna notifica, nessun frame | Timeout positivo: normalmente bloccante | Conservato, minimo 1 tick anche se conversione ms produce zero |
| Notifiche continue, batch brevi/vuoti | Nessuna pausa garantita | Budget comune a tutti i cicli e pausa reale indipendente dalle notifiche |
| Traffico con buffer continuamente pieni | Limite di 32 passaggi, pausa solo al limite | Anche budget batch di 500 us a fine passaggio; backlog ripreso senza nuovo edge |
| INT persistentemente LOW senza flag | Controllo linea/registri e ritorno | Polling bloccante conservato; non viene inventato un livello IRQ come frame CAN |
| ERRIF ripetuti | Possibili risvegli rapidi con zero frame | Clear selettivo conservato, contatori di errore e budget di scheduling |
| Startup non completato | Attesa con delay 1 tick | Conservata; nessun accesso SPI prima di receiver_ready |
| Modalità persa/lettura invalida | Reset in Configuration e sospensione worker | Conservato; mai fallback Normal/TX |
| Logging frame/overflow/anomalie | Alcuni log nel task RX | Copia dati/contatori in RAM, stampa dal loop Arduino |

`CooperativeTaskBudget` impone una pausa dopo 4 ms senza un punto di blocco
dimostrato, o dopo 32 turni per CAN anche con clock molto grossolano. Per
Driving il fallback è 1024 unità leggere: evita di sospendere inutilmente ogni
pochi elementi di una scansione raw veloce. Non usa `taskYIELD()`: un yield
lascia READY il task ad alta priorità e non garantisce l'esecuzione di idle.

La pausa forzata è `vTaskDelay(2)`, **in tick**, non `pdMS_TO_TICKS(1)`. Anche
iniziando subito prima del bordo del tick assicura almeno un tick intero di
blocco. Sul target reale dura circa 1..2 ms. Le notifiche possono accumularsi,
ma non interrompono tale sospensione. I batch con lavoro pendente vengono
ripresi tramite un take non bloccante e la rilettura dei flag, senza aspettare
un altro fronte GPIO. Il budget si azzera anche dopo un timeout positivo oppure
quando viene osservato che IDLE0 ha realmente lavorato durante l'attesa: gli
IRQ ordinari che già permettono idle non pagano una pausa aggiuntiva periodica.

Il limite 500 us si verifica a fine passaggio, dopo aver servito entrambi i
buffer secondo l'ordine preesistente. Non interrompe una transazione SPI né
scavalca la verifica LISTEN_ONLY. Non è un deadline hardware assoluto: un
passaggio, una preemption o una chiamata HAL possono allungarne la durata.
I flag di overflow rimangono osservazioni sticky, non conteggi esatti dei frame
persi. Due buffer non garantiscono acquisizione lossless su un bus saturo
durante una pausa RTOS; contatori e gap vanno misurati sul traffico reale.
Con tick da 10 ms le pause durano 10..20 ms e la ricezione veloce è limitata:
la configurazione produttiva resta 1 ms; i test a 10 ms verificano che non si
creino delay zero, non certificano prestazioni CAN a quel tick rate.

Affinità e priorità di CanRx non sono cambiate. Il problema non è stato
spostato sull'altro core. Nessun feed manuale, disabilitazione TWDT, deregistro
di IDLE0, aumento timeout, flash/erase o modifica delle partizioni.

## Osservazione reale di IDLE0 e diagnostica

Un idle hook aggiuntivo registrato **per CPU0** aggiorna soltanto due atomiche
32 bit: conteggio passaggi e ultimo tick. Ritorna true, senza SPI, log, heap,
attese o API watchdog. Non sostituisce l'hook TWDT. Se non è disponibile uno
slot, viene segnalato `idle0_probe=0`; il fix di scheduling resta operativo.

Il loop Arduino stampa `CAN-SCHED` ogni secondo per i primi 10 secondi dopo
lo startup CAN e poi nel riepilogo a 60 s. Legge solo snapshot RAM: il task RX
resta unico proprietario SPI. I contatori includono:

- `cycles`, `wakes`, `edges`, `polls`, `immediate`: cicli, take con notifica,
  valore notifiche consumato, timeout di polling e prosecuzioni senza attesa;
- `isr_calls`: chiamate effettive dell'ISR GPIO, separate dalle notifiche;
- `empty_wakes`, `frames`: risvegli notificati senza frame validi e frame letti;
- INT, CANINTF/EFLG campionati e relativi OR cumulativi `*_seen`, ERRIF e overflow;
- core RX, tick period, ultimo/massimo ciclo comprendente la notification wait,
  massimo servizio SPI, intervallo massimo senza blocco dimostrato;
- `active_us`: durata di un servizio iniziato ma non ancora terminato, utile per
  riconoscere anche una chiamata SPI/HAL bloccata, senza una lettura SPI dal logger;
- pause forzate, tempo in pause/notifiche, stack watermark RX in byte;
- `idle0_probe`, `idle0`, `idle0_gap_ms`: disponibilità osservatore, progressione
  reale di IDLE0 e tempo dall'ultimo suo tick osservato. Non sono CPU-percent.

Il logging healthy di frame, overflow ed anomalie non viene più eseguito da
CanRx. I dati debug sono copiati al massimo una volta al secondo in RAM; il
logger li formatta altrove. Restano i log di inizializzazione e di guasto fatale,
che arrestano la ricezione invece di alimentare un loop ad alta frequenza.

## Driving Analytics

Il consumer esistente aveva già una pausa finale di 5 ms, ma prima poteva
eseguire scansioni lunghe (3200 campioni, 32768 source frames) per pianificare
una finestra. Sono stati inseriti checkpoint cooperativi a budget durante
scansioni, emissione chunk e consumo delle osservazioni. Nessun lock analytics
o SPI è mantenuto durante le pause. Il delay finale ha comunque un minimo
positivo di un tick, anche con tick rate diversi da quello produttivo.

La diagnostica DRIVE espone `fairness_blocks`. Decoder, filtri, 23 categorie,
qualità, timestamp, frame sorgente, schema v1, QoS0 e coda eventi PSRAM sono
preservati. CAN RX resta a priorità superiore al consumer. Rimane importante
osservare backlog/drop analytics sul veicolo, senza attribuire allo scheduler
una garanzia di assenza perdite sotto carico illimitato.

## Test e verifica sul dispositivo

I test eseguono la vera funzione `rxTask()`, non solo `serviceRx()`. Il modello
FreeRTOS distingue take immediati, attese positive e delay zero. Include:

- riproduzione deterministica del vecchio loop a notifiche continue e zero frame;
- bus inattivo oltre 12 s simulati, IRQ continui, un frame per risveglio,
  backlog continuo senza nuovi fronti, ERRIF ripetuti e pin LOW senza flag;
- frame che arrivano durante una vera attesa: nessuna pausa forzata superflua;
- slot idle-hook esauriti, clock grossolano, timestamp oltre il limite 32 bit,
  barriera startup, progressione idle, watermark e budget dei servizi;
- combinazioni interrupt/polling, log on/off, tick 1 e 10 ms;
- finestre analytics complete/sovrapposte, pause in scansione, QoS0/offline/retry,
  memoria PSRAM, fixture dei due viaggi e tutte le regressioni host esistenti.

I tempi host simulati non sono misure del MCP2515 reale. Build/test effettivi
sono registrati al termine della verifica; nessun test hardware è stato eseguito.

### Risultati effettivi

- `test/run_host_tests.ps1`: PASS, exit 0; detector, runtime, queue PSRAM,
  CAN/scheduling, snapshot v5/v4, MQTT QoS0/offline/retry, modem, GNSS, LED,
  I2C, diagnostica e layout originale delle partizioni.
- Dopo l'ultima ottimizzazione del campionamento stack, `test/run_can_tests.ps1`
  rieseguito: PASS, exit 0. Otto combinazioni di tick/interrupt/log più snapshot
  e trasporto; verificata anche la singola scansione stack negli storm brevi.
- Serial logger Python: PASS, 10 test. Replay viaggi: 756 frame e 1210 valori
  DBC concordi. `git diff --check`: PASS.
- PlatformIO build finale isolata: PASS, exit 0. RAM statica 210608/327680 byte
  (64,3%), programma 411485/3342336 byte (12,3%). Runtime analytics host:
  3915400 byte PSRAM, sotto il vincolo statico di 4 MiB.
- Artefatto verificato: `.pio/watchdog_verified_build/esp32-s3-devkitc-1/firmware.bin`,
  411856 byte, SHA256
  `637dd51efbb473cd5adaeba322260c8bdf5b882897afa635d411325468db0d4b`.
  Partizioni della build isolata decodificate e confrontate con l'originale:
  invariate. La directory separata evita l'interferenza osservata nella cartella
  standard, dove un ELF era scomparso fra il controllo dimensioni e elf2image.
- Verificata anche la build con diagnostica I2C attiva: PASS. Durante il lavoro
  il file condiviso `platformio.ini` è stato modificato a `I2C_DIAG_ENABLED=false`
  fuori dalla patch watchdog. Il valore è stato preservato e l'artefatto finale
  è stato ricompilato con tale configurazione; nessun ripristino della modifica
  altrui. Il test host I2C copre entrambe le configurazioni.

Per ripetere questa build nel workspace Windows:

```powershell
$env:PLATFORMIO_CORE_DIR = (Resolve-Path .pio/pio-core).Path
$env:PLATFORMIO_BUILD_DIR = Join-Path (Get-Location) '.pio/watchdog_verified_build'
& "$env:USERPROFILE\.platformio\penv\Scripts\python.exe" -m platformio run
```

Nessun `upload`, `erase`, modifica sdkconfig/watchdog o tabella partizioni.

Dopo un deploy eseguito dall'utente, registrare almeno 60..120 s di seriale:

1. `idle0_probe=1` e `idle0` deve aumentare tra i riepiloghi. `idle0_gap_ms` deve
   restare molto inferiore ai 5000 ms del TWDT, non salire verso il timeout.
2. Con CAN inattivo: `frames` fermo, `polls` cresce, idle progredisce; INT HIGH
   e flag nulli sono il caso normale. LOW senza flag indica problema elettrico.
3. Se `isr_calls/wakes/empty_wakes` crescono senza frame, controllare `*_seen`:
   ERRIF/EFLG indicano errori controller; ISR numerosi senza flag suggeriscono
   un problema della linea. Notifiche senza ISR suggeriscono un'altra sorgente.
4. Sotto burst/IRQ continui, `forced_blocks` può crescere e idle deve continuare
   ad avanzare. Confrontare overflow, frequenze, gap CAN e backlog Driving.
5. Se `cycles` si ferma e `active_us` cresce fino a secondi, indagare il punto
   SPI/HAL/hardware che non ritorna: non dichiararlo risolto disabilitando il WDT.
6. Verificare rete, telemetria v5, QoS0 e watermark con PSRAM e traffico reali.

File: `src/mcp2515_spi_test.cpp`, relativo header e tag log;
`include/cooperative_task_budget.h`, `src/driving_runtime.cpp`; fixture scheduler
CAN/idle-hook, test RX/runtime e runner CAN; documentazione. Partizioni intatte.

Inventario completo: `include/app_log.h`, `include/mcp2515_spi_test.h`,
`include/cooperative_task_budget.h`, `src/mcp2515_spi_test.cpp`,
`src/driving_runtime.cpp`, `test/can_host/freertos/FreeRTOS.h`,
`test/can_host/freertos/task.h`, `test/can_host/esp_freertos_hooks.h`,
`test/mcp2515_service_test.cpp`, `test/driving_runtime_test.cpp`,
`test/run_can_tests.ps1`, `docs/can_task_watchdog.md`,
`docs/driving_analytics.md`, `PROJECT_CONTEXT_FOR_CHATGPT.md`.
