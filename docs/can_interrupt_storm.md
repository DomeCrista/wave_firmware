# MCP2515: interrupt senza sorgente controller

> Configurazione corrente: INT su **GPIO9**, costante unica e diagnostico
> `can-int-diagnostic`. Vedere [migrazione GPIO9 e analisi stack](can_int_gpio9_stack.md).
> I riferimenti GPIO8 nelle prove precedenti sono storici.

> Successiva prova hardware: lo storm persiste con INT scollegato, camera
> scollegata/DIP OFF e GPIO8 libero. Audit SDK/binario e nuova prova isolata:
> [gpio8_disconnected_diagnosis.md](gpio8_disconnected_diagnosis.md).
> L'HAL IDF 4.4.7 cancella già i pendenti su disable/enable; non è dimostrato
> che il riarmo generi una causa software. Il contenimento dello storm descritto
> qui non costituisce una diagnosi della sorgente elettrica.

## Evidenza e causa dimostrabile

Il log fornito mostra 295296 chiamate ISR in circa 9,8 s, 59065 risvegli
senza frame, `INT=HIGH`, `CANINTF_seen=0`, `EFLG_seen=0`, zero errori e overflow.
Il contatore ISR viene incrementato soltanto nel callback registrato su GPIO8:
non è il contatore FreeRTOS interpretato erroneamente come interrupt.
Notifiche continuamente disponibili spiegano `polls=0` e circa cinque ISR per
risveglio, ma non generano esse stesse fronti GPIO.

Il difetto software dimostrato è il percorso IRQ sempre abilitato, con una
notifica per ogni callback, senza mascheramento o qualificazione della sorgente.
Una sorgente GPIO anomala viene amplificata in attività continua di CanRx/SPI.
La correzione precedente del watchdog garantisce idle, ma non limita questa
attività inutile. Il nuovo percorso viene verificato anche contro falsi fronti.

L'audit dei sorgenti non trova un secondo proprietario di GPIO8: SPI usa
4/5/6/7, I2C 15/16, UART modem 18/17, LED 38. GNSS usa il modem. È aggiunto un
assert statico contro conflitti del pin INT con i pin configurabili di bordo.
Non c'è `attachInterrupt()` nel percorso CAN: si usa direttamente il servizio
GPIO IDF condiviso, `GPIO_INTR_NEGEDGE`, pull-up interno e un solo handler.
Arduino `pinMode` conserva il precedente tipo IRQ; il firmware disabilita ora
esplicitamente GPIO8 prima di impostare NEGEDGE e registrare il callback.

Il driver IDF distribuisce il callback in base allo stato interrupt hardware;
CanRx non richiama la ISR e non genera fronti software. Si veda il
[driver GPIO ESP-IDF 4.4.7](https://github.com/espressif/esp-idf/blob/v4.4.7/components/driver/gpio.c).
Le normali cause RX restano latched finché non si legge il buffer; il vecchio
log non ne osserva nessuna, né osserva ERRIF. Questo distingue lo storm da un
carico CAN normale. **Non prova quale difetto fisico abbia causato i fronti.**
Disturbi, cablaggio sul pin sbagliato, partitore/livelli, impulsi brevi e una
configurazione GPIO modificata a runtime richiedono le misure sotto descritte.
Non viene attribuito all'ESP32-S3 un erratum GPIO del vecchio ESP32:
[errata ufficiali S3](https://docs.espressif.com/projects/esp-chip-errata/en/latest/esp32s3/index.html).

## Correzione integrata

1. La ISR campiona GPIO8, conta LOW/HIGH, maschera **solo GPIO8** e invia una
   sola notifica per riarmo. Un callback già distribuito viene contato come
   `coalesced`. Non legge SPI, non stampa, non alloca, non tocca CANINTE/RXIF.
2. CanRx continua a leggere CANINTE, CANINTF ed EFLG e a drenare entrambi i
   buffer. Un risveglio è `valid` se osserva flag abilitati o overflow;
   `unbacked` se manca tale evidenza. Zero frame non equivale a IRQ spurio:
   ERRIF/overflow sono cause valide. I contatori sono per batch, non per fronte.
3. Con causa valida e drenaggio completato, riarmo immediato. Con backlog, il
   task riprende subito senza attendere altri fronti e senza riarmare inutilmente.
4. Con causa non confermata, GPIO8 rimane temporaneamente mascherato. Il
   polling continua ogni `max(1, pdMS_TO_TICKS(1))` tick; il backlog non aspetta
   il timeout. Una causa valida termina subito il recupero; altrimenti si
   riprova comunque dopo 8 intervalli di polling, anche con linea LOW anomala.
   Non esiste disabilitazione permanente in risposta a uno storm.
5. Dopo il riarmo si rilegge CANINTF: un arrivo durante il mascheramento che
   abbia lasciato INT già LOW viene drenato senza aspettare il prossimo poll.
   Lo stato atomico viene pubblicato prima dell'enable, così una nuova ISR
   può mascherare nuovamente senza essere sovrascritta dal task.
6. Un tipo interrupt alterato viene registrato e riportato a NEGEDGE; aumentano
   `config_repairs`. Mux, pull e direzione sono campionati senza scriverli a
   runtime, per non nascondere conflitti con altre periferiche.

Gli 8 intervalli regolano il **riarmo GPIO**, non l'accettazione dei frame:
non c'è debounce temporale CAN e i flag RX vengono sempre serviti. Il polling
non può garantire assenza di overflow su un MCP2515 a due buffer: EFLG sticky,
contatori raw e qualità Driving continuano a rendere rilevabili le perdite.
Un bit di overflow non permette di contare tutti i frame persi.

Restano i budget batch di 500 us/32 passaggi e di scheduling 4 ms/32 turni,
con pausa realmente bloccante di 2 tick. Nessuna modifica a TWDT, LISTEN_ONLY,
timing CAN, protocolli, partizioni, Driving Analytics, v5, QoS0, PSRAM, GNSS,
I2C o proprietà UART/SPI. I nuovi dati sono diagnostica locale, non campi wire.

## Diagnostica e metriche attese

Il nuovo riepilogo `CAN-IRQ` segue la cadenza precedente: una volta al secondo
nei primi 10 s, poi ogni 60 s. Nessun log nel task RX durante servizio sano.

| Campo | Significato / valore sano |
|---|---|
| `INT`, `CANINTF`, `CANINTE`, `EFLG` | Campioni task, non atomici rispetto al bus; CANINTE atteso 0x23 |
| `isr_low`, `isr_high` | Livello all'ingresso ISR; HIGH può anche essere un impulso già terminato |
| `valid`, `unbacked` | Risvegli con/senza evidenza nei registri, non prova elettrica definitiva |
| `polled_rx` | Batch RX senza notifica, incluso recupero da fronte perso e backlog |
| `masked`, `rearms`, `recovery` | Stato corrente, riarmi e ingressi nel recupero |
| `type`, `cpu_mask` | Tipo osservato: 2=NEGEDGE; mask CPU zero durante mascheramento |
| `input`, `output`, `pullup`, `pulldown`, `function`, `route` | Attesi 1,0,1,0,1,256 su ESP32-S3 GPIO8 |
| `config_repairs` | Atteso zero; un aumento dimostra alterazione del tipo IRQ |

Con linea sana HIGH e nessun traffico: zero ISR, `unbacked=0`, poll e idle in
crescita. Con falsi fronti persistenti senza flag, tick reale da 1 ms: circa
125 tentativi IRQ/s o meno, anziché 30000/s; continuano circa 1000 poll/s,
dipendenti da scheduler e durata SPI. Non è una misura dei fronti fisici:
durante mascheramento non vengono conteggiati. Con traffico valido non si
applica questo limite di riarmo. `idle0` deve sempre avanzare e il suo gap
restare molto inferiore ai 5000 ms TWDT. Misurare gli overflow sotto carico.

## Verifiche sul dispositivo ancora necessarie

Nessun flash è stato eseguito. Dopo installazione a cura dell'utente:

1. Registrare almeno 120 s di seriale, prima con CAN inattivo poi attivo.
   Confrontare incrementi ISR, valid/unbacked, recovery, poll, overflow e IDLE0.
2. Misurare contemporaneamente INT all'uscita MCP e GPIO8 all'ingresso ESP,
   insieme a CS/SCK. Usare oscilloscopio per ampiezza/ringing e analizzatore
   logico per correlazione; impulsi brevi possono sfuggire ai campioni software.
3. Verificare massa comune, continuità GPIO8-INT, valori del partitore citato
   nello schema esistente e livelli HIGH/LOW rispetto alle specifiche dei due
   chip. Il pull-up interno debole non dimostra un collegamento elettrico sano.
4. Se si vedono impulsi su entrambi i punti senza flag, verificare controller,
   alimentazione e SPI. Se solo su GPIO8, verificare cablaggio/partitore/diafonia.
   Se GPIO8 è fisicamente stabile ma i callback aumentano, confrontare mux,
   type/config_repairs e il firmware realmente installato; non chiamarlo bounce.
5. Provare traffico continuo e burst con contatore sequenza esterno, fronte
   perso/INT bloccato LOW e ripristino della linea. Confrontare frame ricevuti e
   overflow; poi verificare Driving, v5, MQTT offline/retry, GNSS e I2C reali.

## Test e file

La matrice host CAN copre tick 1/10 ms, IRQ on/off e log on/off. Esegue il
codice CanRx reale con GPIO/MCP/scheduler simulati: HIGH stabile, LOW valido,
falsi callback, duplicati, recupero mascherato, RX con linea HIGH, flag durante
riarmo senza edge, overflow/ERRIF, tipo GPIO alterato, perdita interrupt,
traffico sostenuto, storm e progresso IDLE0. Non sostituisce misure elettriche,
SMP o throughput fisico.

File di questo intervento: `src/mcp2515_spi_test.cpp`,
`include/mcp2515_spi_test.h`, `include/app_log.h`,
`test/mcp2515_service_test.cpp`, `test/can_host/driver/gpio.h`,
`test/can_host/soc/gpio_struct.h`, `test/can_host/soc/io_mux_reg.h`, questo
documento e i riferimenti in `docs/can_task_watchdog.md` e
`PROJECT_CONTEXT_FOR_CHATGPT.md`. `test/test_driving_partitions.py` ora rispetta
`PLATFORMIO_BUILD_DIR` per verificare il binario effettivamente compilato anche
in una directory isolata, senza cambiare alcuna partizione. Le altre modifiche presenti nel workspace
appartengono agli interventi precedenti e sono preservate.

Build PlatformIO riuscita: RAM statica 210792/327680 byte (64,3%), programma
413073/3342336 byte (12,4%). Binario 413440 byte in
`.pio/irq_verified_build/esp32-s3-devkitc-1/firmware.bin`, SHA256
`7451446d154c6d9938bc1258cb00ffa1287fa834103260387a219d8b79f1d77a`.
Le sei partizioni del binario prodotto coincidono con la tabella originale.
I 10 test del logger seriale PC passano.

Suite host completa superata (exit 0), inclusi tutti gli 8 assetti CAN,
Driving/23 categorie, runtime/PSRAM, code MQTT, modem/rete, GNSS, I2C, LED,
diagnostica e controllo partizioni. Replay dei BootID
`13849404589985441739` e `4433761471585251629`: 756 frame e 1210 valori
fisici confrontati con i dati DBC conservati; non è una validazione del
numero di eventi atteso nei viaggi. Log:
`.pio/irq_verified_build.log`, `.pio/irq_host_full_verified.log`,
`.pio/irq_serial_logger.log`. Il primo avvio della suite si fermava solo
sul vecchio percorso fisso di partitions.bin; dopo l'adeguamento del test al
build directory effettivo, la riesecuzione completa termina correttamente.

Comandi PowerShell (solo build/test):

```powershell
$env:PLATFORMIO_CORE_DIR = (Resolve-Path .pio/pio-core).Path
$env:PLATFORMIO_BUILD_DIR = Join-Path (Get-Location) '.pio/irq_verified_build'
$env:PLATFORMIO_SETTING_ENABLE_TELEMETRY = 'no'
& "$env:USERPROFILE/.platformio/penv/Scripts/python.exe" -m platformio run
powershell -NoProfile -ExecutionPolicy Bypass -File test/run_host_tests.ps1
python -B -m unittest discover -s test -p test_serial_logger.py -v
```
