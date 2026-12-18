# MCP2515: analisi primo boot Driving v2

Analisi del 1 novembre 2026, HEAD `fe4eb329073ce1d590085fbf7d727fdc67f9c3c7`.
Baseline richiesta: `a90af65cd5d76804827c327a8c07d6e803fe74d8`, messaggio
`feat; change with gpio9 working`. Il successo hardware della baseline e'
indicato dal messaggio di commit; non e' stato riprodotto durante questa analisi.
Nessun flash, accesso al dispositivo o frame CAN inviato.

## Conclusione e grado di certezza

La causa piu' probabile e' una mancata risposta valida sul percorso SPI verso
MCP2515 al momento del RESET/lettura. Alimentazione non pronta, RESET fisico
attivo, CS/SO/cablaggio e integrita' dei segnali sono le prime verifiche.
Non e' possibile attribuire una causa fisica precisa ai cinque byte zero.
L'ipotesi di una race di alimentazione diventa piu' forte solo se il difetto
si ripete a freddo e scompare con il solo riavvio ESP a MCP gia' alimentato.

Non emerge una regressione diretta introdotta da Driving v2: driver, startup,
pin e impostazioni SPI sono identici alla baseline. Nessuna modifica funzionale
al firmware e' applicata: aggiungere retry o abbassare il clock ora potrebbe
mascherare il sintomo senza identificarlo.

## Evidenza dallo storico

`git diff a90af65 HEAD --` e' vuoto per:

- `src/mcp2515_spi_test.cpp`, `include/mcp2515_spi_test.h`;
- `src/main.cpp`, `include/board_pins.h`, `include/can_int_pin.h`;
- `platformio.ini`.

Il blob del driver in entrambe le revisioni e'
`42802f46b12f52340f39047859efb6e09cec11df`.
Le modifiche di HEAD riguardano analytics, codec/protobuf Driving, test,
documentazione e strumenti di consegna. Non modificano SPI, CS, RESET o INT.
Le directory `.driving-v2-stage` non sono i sorgenti firmware compilati da `src`.

L'identita' del codice non dimostra l'identita' dei binari: `platform =
espressif32` non fissa una versione e NeoPixel usa un intervallo di versioni.
Mancano nel confronto un manifest della vecchia build e una misura elettrica.
La build corrente usa Espressif32 7.1.3, framework Arduino
4.20017.260907+sha.dcc1105b e NeoPixel 1.15.5.

## Verifiche richieste

| Punto | Sequenza attuale e confronto con baseline | Implicazione |
| --- | --- | --- |
| SPI / CS / RESET | CS precaricato HIGH, `pinMode(7, OUTPUT)`, `spi.begin(4,6,5,7)`, CS HIGH; transazione, CS LOW, `0xC0`, CS HIGH, fine transazione | Ordine coerente e invariato. CS e' software; l'ordine parametri begin e' SCK, MISO, MOSI, SS. |
| Alimentazione | Nessuna attesa esplicita ne' power-good MCP prima del primo RESET. Prima di CAN vengono avviati logger, diagnostica memoria, LED e costruzione della coda statica | Non esiste un tempo minimo garantito dal raggiungimento della tensione valida del MCP. Il tempo di boot ESP non misura la rampa MCP. |
| Dopo RESET | `delay(10)` prima delle letture | A oscillatore gia' stabile a 8 MHz, 128 cicli corrispondono a 16 us: 10 ms non sono evidentemente troppo brevi. Non garantiscono alimentazione o avvio del quarzo. |
| Clock / mode | Ogni `select()` usa FSPI, `SPISettings(10000000, MSBFIRST, SPI_MODE0)` prima di CS LOW | Mode 0 e 10 MHz sono supportati dal chip. 10 MHz e' il limite nominale; margini elettrici del modulo non misurati. |
| GPIO | Un solo proprietario SPI applicativo individuato. UART 18/17, LED 38, I2C 15/16, INT 9 | Nessuna sovrapposizione trovata sui pin 4/5/6/7. INT su GPIO9 non e' CS e viene configurato solo dopo il successo della configurazione CAN. |
| Registri | READ `0x03`, indirizzo, dummy `0x00`; CANSTAT `0x0E`, CANCTRL `0x0F`, CNF1/2/3 `0x2A/29/28`, letture distinte | Indirizzi e protocollo coerenti. Sono rifiutati tutto zero, tutto uno, OPMOD/REQOP diversi da Configuration. |
| Driving v2 | `driving::begin()` avviene dopo `runMcp2515SpiTest()`. Prima di CAN si costruisce solo la coda fissa, invariata | Task analytics, allocazione del Runtime in PSRAM e trasporto non sono attivi al punto di errore. Differenze indirette di binario/timing restano possibili, non dimostrate. |
| Retry | Un RESET iniziale; in errore `failed()` manda un secondo RESET di contenimento e disabilita il servizio | Non ci sono retry di detection. Nel percorso del log ci sono due RESET complessivi, 20 ms di delay espliciti. Il loop non riprova e non crea CanRx. |
| Diagnostica | Il messaggio di errore unisce assenza e modo inatteso; i registri sono DEBUG | Manca una distinzione affidabile tra risposta SPI assente, instabile e modo inatteso. |

Riferimento hardware: [Microchip DS20001801K](https://ww1.microchip.com/downloads/en/DeviceDoc/MCP2515-Family-Data-Sheet-DS20001801K.pdf),
sezioni 8, 9, 10 e 12, tabella 13-6. Il timer OST richiede 128 cicli;
il chip accetta SPI mode 0 e 3, fino a 10 MHz. Il nominale dopo reset e'
CANSTAT `0x80`, CANCTRL `0x87` (per CANSTAT conta soprattutto OPMOD
`& 0xE0 == 0x80`). CNF tutti zero e' normale dopo reset; CANSTAT/CANCTRL
entrambi zero non e' la firma attesa.

### Clock effettivo: cosa sappiamo

Nel framework installato, `SPIClass::begin()` parte dal default 1 MHz;
`beginTransaction()` applica il divisore relativo ai 10 MHz richiesti prima
di qualsiasi byte RESET/READ. Quindi il RESET non viene deliberatamente
trasmesso a 1 MHz. Con APB 80 MHz, 10 MHz e' rappresentabile esattamente.
Il log stampa tuttavia una costante, prima della prima transazione: non e'
una misura del divisore, del clock APB, della riuscita di begin o dei segnali.

La conferma software proposta e' leggere `spi.bus()` e, dopo l'applicazione
delle impostazioni, `spi.getClockDivider()` con
`spiClockDivToFrequency()`. Il getter HAL installato legge direttamente il
registro del divisore senza lock; eseguire la diagnostica dal proprietario SPI
durante lo startup, senza introdurre un secondo task di accesso al bus.
La verifica fisica definitiva e' la misura di SCK durante RESET e READ.

## Interpretazione del log fornito

`MCP2515 RESET sent` significa solo che l'API di trasferimento e' stata chiamata
e che la pausa successiva e' terminata. SPI non fornisce un ACK del dispositivo.
Byte tutti zero sono compatibili sia con SO/MISO che non risponde (basso,
scollegato o percorso non instradato) sia con un chip non correttamente
resettato. Non provano NORMAL, ne' escludono un problema su MOSI/CS.

Attenzione a `failed()`: invia un ulteriore RESET PRIMA di `debugRegisters()`.
Un dump immediatamente prima di `CAN disabled` potrebbe quindi descrivere il
secondo reset, anziche' il primo tentativo. Il dump iniziale e' invece prima
di `failed()`. Nel log completo occorre mantenere entrambi con timestamp.

`CAN-SCHED cycles=0 frames=0` e' una conseguenza attesa del ritorno anticipato:
CanRx non viene creato. Non dimostra starvation o un guasto dello scheduler.
L'attuale allowlist non permette NORMAL, LOOPBACK, TXREQ o buffer TX;
su detection fallita non viene richiesta neppure LISTEN_ONLY.
Fail-closed descrive il comportamento software: senza risposta SPI non si puo'
certificare il modo fisico del chip o la ricezione del RESET di contenimento.

## Diagnostica proposta prima di cambiare la sequenza

1. Conservare il log completo da avvio, distinguendo primo dump e dump dopo
   reset di contenimento; registrare revisione e versioni dei pacchetti.
   Annotare boot a freddo o solo reset ESP. Non flashare durante questa analisi.
2. Alla prossima sessione hardware autorizzata, acquisire insieme VDD al MCP,
   RESET fisico, CS, SCK, SI e SO. Verificare tensione valida prima di CS LOW,
   RESET rilasciato e oscillatore avviato (preferire CLKOUT, nominalmente
   Fosc/8 dopo reset). Controllare massa comune, connessioni e DIP/camera;
   il log su GPIO9/CAM non dimostra un conflitto elettrico sui pin SPI.
3. Decodificare `C0`, poi `03 0E 00` e `03 0F 00`: SCK idle LOW,
   campionamento sul fronte di salita, CS LOW per l'intero comando, CS HIGH
   tra comandi. Confrontare SO al chip e MISO sul GPIO6: risposta al chip ma
   zero lato ESP restringe il problema al percorso/routing MISO.
4. Proporre una build diagnostica esplicita che termini SEMPRE dopo la verifica
   Configuration, senza richiedere LISTEN_ONLY e senza creare CanRx/ISR.
   Non usare l'inizializzazione ordinaria per una prova di sola detection.
   Registrare uptime prima del primo comando, bus disponibile, divisore e
   frequenza calcolata, mode/order richiesti e un audit read-only della GPIO
   matrix/IO mux dei pin 4/5/6/7. Nessuna modifica automatica dei mux.
5. Nella stessa diagnostica, conservare fino a tre snapshot con timestamp
   prima di altri RESET, a intervalli limitati (es. 0/5/20 ms dopo la pausa
   iniziale). Distinguere `ALL_ZERO`, `ALL_FF`, `INCONSISTENT`,
   `UNEXPECTED_MODE`, `CONFIG_OBSERVED`. Zero/FF sono indizi, non prove di
   disconnessione. Risposte ripetibili e diverse fra registri favoriscono
   l'ipotesi di uno stato inatteso, ma non certificano da sole SPI.
6. Solo dopo aver osservato Configuration in modo coerente, usare il test
   CNF1 gia' esistente (toggle, lettura, ripristino e verifica) come prova
   ulteriore di comunicazione. Nessuna scrittura di prova con modo non
   verificato; nessun registro TX. Arrestare poi la diagnostica in Configuration.
7. Separare gli esperimenti: prima mantenere 10 MHz e osservare le letture
   ritardate; solo in una prova successiva confrontare 1 MHz a timing invariato.
   Recupero dopo attesa favorisce readiness; recupero solo a bassa frequenza
   favorisce margine SPI/livelli/forma d'onda. Nessuno dei due identifica da
   solo il componente fisico guasto.

## Quando introdurre retry bounded

Non e' dimostrato che serva un nuovo RESET. Se un READ successivo vede
Configuration senza RESET aggiuntivo, partire da una verifica bounded del modo
e dal requisito di power readiness. Se invece solo il RESET successivo
recupera il chip, valutare una sequenza con al massimo tre RESET totali,
includendo nel budget anche quello di contenimento, e una deadline globale
esplicita (per esempio 150 ms di policy applicativa, non un valore di datasheet).
Non introdurre ripartenze dal loop o dal timer di diagnostica.

Qualunque futura modifica deve mantenere: nessuna richiesta NORMAL, nessuna
trasmissione CAN, nessun worker/ISR prima della verifica, conteggio e causa
di ogni tentativo, snapshot prima del reset che cancellerebbe l'evidenza,
fallimento definitivo alla scadenza. Validare con fault injection zero/FF
permanenti, risposta tardiva, modo inatteso e letture instabili; verificare
il limite totale di RESET e l'assenza di attivita' SPI dal loop dopo errore.

## Verifica locale

Esiti della sessione:

- `pio run -e esp32-s3-devkitc-1`: SUCCESS, RAM 212368/327680 byte,
  flash 423341/3342336 byte. Eseguito con il pio della penv locale.
- `powershell -NoProfile -ExecutionPolicy Bypass -File test/run_host_tests.ps1`:
  exit 0, suite completa superata (Driving, CAN, GPIO/IRQ, telemetry, MQTT,
  modem/rete, LED, I2C, GNSS, diagnostica, partizioni e budget stack).
- CAN verificato con tick 1/10 ms, interrupt 0/1 e logging 0/1,
  oltre all'override INT su GPIO10.
- `git diff --check`: nessun errore. Unica aggiunta: questo rapporto.

Le fixture host auditano i comandi SPI e rifiutano richieste NORMAL e scritture TX; coprono
gia' assenza zero/FF, errori read/write, timeout LISTEN_ONLY e fallimenti task.
Simulano il chip: non misurano rampa VDD, CS, SCK, mux reali o oscillatore.
