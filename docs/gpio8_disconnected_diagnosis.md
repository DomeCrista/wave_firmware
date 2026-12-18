# GPIO8 con INT scollegato: evidenze e prova isolata

> Configurazione corrente: INT su **GPIO9**, costante unica e diagnostico
> `can-int-diagnostic`. Vedere [migrazione GPIO9 e analisi stack](can_int_gpio9_stack.md).
> I riferimenti GPIO8 nelle prove precedenti sono storici.

## Stato della diagnosi

Il confronto dell'utente (120/251/~649 ISR sia collegato sia scollegato)
esclude che il filo INT del MCP2515 sia necessario per lo storm. L'utente ha
confermato anche **camera fisicamente scollegata, DIP CAM OFF e GPIO8
completamente libero da fili, partitore, resistenze e breadboard**.
Non attribuiamo quindi gli impulsi alla camera attiva o a un partitore rimasto
collegato. Non è ancora dimostrata la sorgente degli impulsi all'interno della
scheda: occorrono la prova isolata e/o una misura del pad. Non è corretto
chiamare questo intervento una correzione fisica già verificata sul dispositivo.

I circa 125 callback/s sono la frequenza massima imposta dal precedente
recupero di 8 tick a 1 kHz, non una misura della frequenza del disturbo. Due
sorgenti sufficientemente frequenti possono produrre gli stessi contatori.
La precedente modifica conteneva il carico CPU: non dimostrava la rimozione
della causa. Non si aggiungono debounce, finestre più lunghe o filtri per
nascondere il fenomeno.

La riga completa successivamente fornita a uptime ~900945 ms conferma
112563 ISR, 112563 unbacked, 112562 riarmi, zero RX e zero riparazioni del tipo.
Input=1, output=0, route=256, function=1, pullup=1: nessuna configurazione
task stabilmente errata è visibile. `masked=1/cpu_mask=0` è uno stato normale
del recupero temporaneo; i riarmi continui provano che non è uno stop permanente.
`INT=1` è un campione task successivo e non smentisce un LOW nella ISR.

## Verifiche software e hardware documentali

SDK effettivo: Arduino ESP32 con ESP-IDF **4.4.7**, target ESP32-S3, qio_opi.
Sono stati letti gli header installati e disassemblato il firmware precedente.

| Verifica | Risultato |
|---|---|
| `gpio_types.h`, `esp32-hal-gpio.h` | `GPIO_INTR_NEGEDGE=2`, `FALLING=0x02`: fronte di discesa, non livello LOW |
| Argomento del callback nel binario | `gpio_get_level(8)`, non GPIO diverso o notifica ricalcolata |
| Lettura API nel binario | Legge `GPIO_IN` (offset 0x3C), shift di 8 e maschera bit 0 |
| HAL disable | Disabilita int_ena, poi W1TC del solo bit GPIO8 |
| HAL enable | W1TC del solo bit GPIO8, poi int_ena=1 |
| Registro che forza una causa software | `GPIO_STATUS_W1TS`, offset 0x48; diverso da W1TC, offset 0x4C |
| Firmware applicativo | Nessuna scrittura W1TS, nessuna chiamata diretta della ISR, nessun `attachInterrupt` duplicato |
| Proprietari configurati nel codice | SPI 4/5/6/7, CAN INT 8, I2C 15/16, modem 18/17, LED 38 |

Riferimenti primari:
[HAL 4.4.7](https://github.com/espressif/esp-idf/blob/v4.4.7/components/hal/gpio_hal.c),
[driver GPIO 4.4.7](https://github.com/espressif/esp-idf/blob/v4.4.7/components/driver/gpio.c),
[LL ESP32-S3](https://github.com/espressif/esp-idf/blob/v4.4.7/components/hal/esp32s3/include/hal/gpio_ll.h).
Il servizio IDF di questa versione richiama i callback prima del clear finale;
il mask nel nostro callback può già cancellare il bit. Leggere lo stato dopo
il mask perde dunque proprio l'evidenza da verificare. Un clear ulteriore al
riarmo non è una correzione motivata: l'HAL lo fa già.

L'audit precedente dei soli proprietari software era incompleto rispetto alla
scheda reale: lo schema Waveshare V2 e il pinout ufficiale mostrano GPIO8
condiviso con **CAM Y3**, GPIO7 con **CAM Y2**, GPIO4/5/6 con TF CMD/CLK/DATA;
I2C 15/16 è condiviso con SIO della camera. Queste connessioni fisiche non
appaiono come un secondo proprietario nella GPIO matrix. La camera è già
scollegata nel caso dell'utente: questa condivisione è documentata, non è una
prova che la camera abbia prodotto lo storm.

Fonti:
[pinout ufficiale, tabella V2](https://docs.waveshare.net/ESP32-S3-SIM7670G-4G/Arduino/),
[schema V2, pagina 1](https://files.waveshare.com/wiki/ESP32-S3-A-SIM7670X-4G-HAT/ESP32-S3-A-SIM7670X-4G-V2.pdf#page=1).
Non viene cambiato il pin o pilotata l'alimentazione di una periferica senza
aver verificato un collegamento fisico alternativo.

## Nuova evidenza nella ISR applicativa

`gpio8::Probe::capture()` è condiviso tra CanRx e la prova isolata. Prima di
contatori, notifiche e mask legge:

1. intero `GPIO_IN`;
2. `GPIO_STATUS` e `GPIO_CPU_INT`;
3. configurazione pin, IO_MUX, selettore/enable/inversione uscita matrix;
4. `gpio_get_level(8)` e nuovamente `GPIO_IN`;
5. core e timestamp monotono a 32 bit in microsecondi (wrap circa 71 minuti).

Conserva il primo e l'ultimo campione coerentemente, più conteggi raw/API
HIGH/LOW, presenza del bit pending e discrepanze API con raw prima/dopo uguale.
`isr_low` mantiene il significato precedente: risultato LOW dell'API letto
**nella ISR prima del mask**, non dedotto da CANINTF, INT task o tipo di edge.
Il nuovo `raw_low` conta invece il bit 8 del primo GPIO_IN. Il registro espone
l'ingresso digitale sincronizzato, non la tensione analogica del pad.

Un disaccordo raw/API richiede indagine, non dimostra da solo corruzione: un
impulso breve potrebbe cadere fra i due campioni raw. Un callback con pending
zero non prova da solo una chiamata software: l'altro core potrebbe avere già
cancellato lo stato letto in precedenza dal dispatcher IDF. Le letture non
sono simultanee al fronte elettrico, ma l'ordine è ora esplicito e verificabile.

CanRx fotografa anche input/stato prima e dopo `gpio_intr_enable`, e controlla
tutte le 256 selezioni d'ingresso matrix una volta al secondo senza modificarle.
La diagnostica Arduino legge copie RAM e non accede a SPI. La sezione critica
della sonda copia soltanto campioni/contatori, senza log, allocazione o UART.

## Firmware diagnostico isolato

Ambiente aggiuntivo **`gpio8-diagnostic`**, selezionato esplicitamente.
L'ambiente predefinito `esp32-s3-devkitc-1` resta il firmware completo.
La prova compila soltanto `src/gpio8_diagnostic.cpp`: configura GPIO8 input con
pull-up, edge FALLING e un solo handler. Non avvia CAN, SPI, Driving, Wire,
GNSS, MQTT o task modem, e non pilota GPIO8 come uscita. Non spegne le
alimentazioni della scheda: un modem alimentato dal DIP resta alimentato.
Non è un sostituto del firmware di acquisizione.

| Tempo dall'inizializzazione | Prova | Attesa con GPIO8 libero sano |
|---|---|---|
| 0..10 s, fase 0/A | Interrupt sempre armato, nessun mask/riarmo periodico | Zero callback |
| 10..20 s, fase 1/B | Mask/riarmo ogni 8 ms; one-shot nel callback | Zero callback, ~1250 riarmi totali |
| 20..30 s, fase 2/C | Interrupt ordinario, **una sola iniezione W1TS** dichiarata a ~20,1 s | Un callback in più, raw/API HIGH, pending bit8 |
| Da 30 s, fase 3/D | Interrupt ordinario, nessuna altra iniezione | Contatore stabile salvo fronti esterni |

La fase C non modifica il livello del pin: dimostra in modo controllato che un
flag GPIO può provocare una ISR con pad HIGH. È presente **solo** nel binario
diagnostico e viene annunciata sul seriale prima della scrittura. Non è usata
per riprodurre o spiegare arbitrariamente le ISR del firmware normale.
Ogni secondo vengono stampati campioni ISR, input task e valori pre/post riarmo.
Il loop fa sempre un'attesa bloccante di almeno un tick; non si modifica il WDT.

Comandi PowerShell di sola compilazione:

```powershell
$env:PLATFORMIO_CORE_DIR = (Resolve-Path .pio/pio-core).Path
$env:PLATFORMIO_BUILD_DIR = Join-Path (Get-Location) '.pio/gpio8_verified_build'
$env:PLATFORMIO_SETTING_ENABLE_TELEMETRY = 'no'
& "$env:USERPROFILE/.platformio/penv/Scripts/python.exe" -m platformio run -e esp32-s3-devkitc-1 -e gpio8-diagnostic
powershell -NoProfile -ExecutionPolicy Bypass -File test/run_host_tests.ps1
```

Nessun upload o erase eseguito. `lib_deps` è vuoto solo nell'ambiente isolato:
non occorre scaricare NeoPixel per una prova che non usa il LED. Il primo
tentativo del diagnostico aveva ereditato la dipendenza e si è fermato per
accesso HTTP non disponibile; la dipendenza superflua è stata rimossa.

## Interpretazione sulla scheda

Conservare la configurazione già confermata: INT esterno e camera scollegati,
GPIO8 senza altri collegamenti, DIP CAM OFF. Dopo installazione a cura
dell'utente, registrare almeno 40 s di diagnostico e confrontare A/B/C/D.

- **A e B pulite, solo C produce HIGH**: il riarmo da solo non riproduce lo
  storm. Confrontare con l'applicazione completa e misurare eventuali impulsi
  correlati a SPI/CS o disturbi di alimentazione; non chiamarli software senza
  misure. Se è presente una TF card, ricordare la condivisione SPI documentata.
- **Solo B produce callback aggiuntivi**: riproduzione legata al riarmo in
  assenza di SPI e servizi applicativi; analizzare raw pre/post enable,
  pendenti e pad all'oscilloscopio. È un indizio riproducibile, non la prova
  automatica che l'API scriva W1TS.
- **A produce callback con raw LOW**: il fenomeno non richiede il riarmo.
  Confrontare bit8, IO_MUX/input enable e tensione del pad con l'oscilloscopio.
- **Raw HIGH / API LOW**: conservare il campione e indagare API/contesto,
  temporizzazione e memoria; `isr_low` da solo non è prova elettrica.
- **C produce LOW con GPIO8 libero**: verificare raw e input enable, poi
  misurare il pad; una iniezione software non deve essere etichettata come fronte.

Nella prova applicativa verificare inoltre progressione `idle0`, overflow e
continuità dei frame, v5, Driving/23 categorie, QoS0, PSRAM, modem e GNSS.
Restano LISTEN_ONLY, polling di recupero e budget anti-starvation precedenti.
Non sono cambiati timing/protocollo CAN, contratto wire, topic o partizioni.

## Test e file

La suite CAN esegue il codice reale in 8 assetti (tick 1/10 ms, IRQ e log
on/off). Sono aggiunti 10000 riarmi senza callback, modello HAL con W1TC e
preservazione bit di altri GPIO, campioni prima del clear, sorgente software
HIGH, fronte LOW, disaccordo API/raw e audit matrix senza modifiche.
Il nuovo test host del diagnostico esegue i suoi veri `setup()/loop()` per
35 secondi simulati, tutte le fasi, una iniezione soltanto, ripristino continuo
e un fronte LOW esterno, senza SPI né task modem. Gli stub non provano i livelli
elettrici o il comportamento analogico della scheda reale.

File: nuovi `include/gpio8_irq_evidence.h`, `include/gpio8_irq_probe.h`,
`src/gpio8_diagnostic.cpp`, `test/gpio8_diagnostic_test.cpp`, fixture
`test/gpio8_host/`; estensioni a `include/mcp2515_spi_test.h`,
`src/mcp2515_spi_test.cpp`, stub GPIO/Arduino/FreeRTOS CAN, test/runner CAN e
`platformio.ini`; documentazione e indice del contesto aggiornati.

## Risultati finali

Entrambe le build PlatformIO sono riuscite e la suite host completa termina
con exit 0: `.pio/gpio8_host_full_verified.log`. Inclusi gli 8 assetti CAN,
diagnostico GPIO8, 23 categorie Driving, runtime/PSRAM, MQTT/offline/retry,
modem, rete, GNSS, I2C, LED, diagnostica e verifica partizioni. Replay dei
BootID 13849404589985441739 e 4433761471585251629: 756 frame sorgente e
1210 valori confrontati con i dati DBC conservati; nessuna pretesa di validare
il numero di eventi reali del viaggio. Anche i 10 test del logger seriale
passano (`.pio/gpio8_serial_logger.log`). `git diff --check` passa.

| Artefatto | RAM statica | Programma | Dimensione .bin |
|---|---|---|---|
| Firmware completo | 211144 byte, 64,4% | 414929 byte, 12,4% | 415296 byte |
| GPIO8 isolato | 18780 byte, 5,7% | 271873 byte, 8,1% | 272240 byte |

Binari, ELF e partizioni sono disponibili sotto
`.pio/gpio8_verified_build/esp32-s3-devkitc-1/` e
`.pio/gpio8_verified_build/gpio8-diagnostic/`.
SHA256 firmware applicativo:
`5c61da9bd1896f247d060a162bd76a77225b6a15affcd781220e590500663d45`.
SHA256 diagnostico:
`6c2a4b04cd999c431cfde19eec33f92d828f9c790806dfb5a67aae77d9fd8cef`.
Entrambe le tabelle binarie coincidono con le sei partizioni originali.

Log build: `.pio/gpio8_production_build.log` e
`.pio/gpio8_diagnostic_build.log`. La produzione è stata ricompilata riusando
la cache `.pio/irq_verified_build` con `--disable-auto-clean`, poi ELF/bin e
partizioni sono stati copiati nella directory degli artefatti sopra indicata.
La modifica iniziale del solo ambiente diagnostico aveva provocato la pulizia
automatica PlatformIO della directory condivisa e quindi un fallimento del
primo controllo host finale per partitions.bin assente. Artefatti ricreati e
suite completa rieseguita: nessuna regressione applicativa residua.

Nel nuovo ELF applicativo è stato verificato anche l'ordine delle istruzioni
ISR: lettura GPIO_IN a offset 0x3C prima di API, contatori, mask e notifiche.
Il binario applicativo non contiene la stringa/ramo SOFTWARE_INJECTION della
prova isolata. Restano da eseguire sul dispositivo reale A/B/C/D e la misura
del pad: i test host non dimostrano la causa fisica dei LOW segnalati.
