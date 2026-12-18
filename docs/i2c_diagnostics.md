# Diagnostica temporanea I2C onboard

Scheda: Waveshare ESP32-S3-SIM7670G-4G V2, SDA GPIO15, SCL GPIO16,
MAX17048 atteso a indirizzo 7 bit 0x36. Nel progetto attuale non era presente
alcun driver Wire/MAX17048: questa modifica aggiunge solo la diagnostica.

In `platformio.ini` cambiare esclusivamente il flag:

```ini
build_flags =
    -DAPP_LOG_LEVEL=0
    -DI2C_DIAG_ENABLED=true
```

Con `false` (default) non vengono inclusi/usati Wire e GPIO dalla diagnostica,
non viene inizializzato alcun controller I2C, non vengono eseguite transazioni
e non vengono riconfigurati GPIO15/16. SDA/SCL sono riportati UNKNOWN: leggere
un ingresso GPIO disabilitato come LOW non dimostrerebbe un corto circuito.
Il log QCRDY mantiene I2C_enabled=0, errori zero e livelli UNKNOWN.

Con `true`:

1. Verifica le assegnazioni condivise in `include/board_pins.h`: UART modem TX18,
   RX17, LED RGB38. Nessun conflitto con 15/16 trovato nel codice attuale.
   Nuove periferiche devono essere aggiunte anche alla lista di pin auditati.
2. Prima di inizializzare Wire legge soltanto i registri GPIO: segnala output
   gia abilitati e routing periferici input/output gia assegnati a GPIO15/16.
   In caso di conflitto salta l'inizializzazione, senza rubare o riconfigurare i pin.
   E un controllo sulle assegnazioni note e sul routing presente, non una prova
   universale di assenza di conflitti elettrici o di futuri usi dinamici dei pin.
3. Wire.begin(15, 16, 100000), timeout transazione 20 ms.
4. Un solo probe per ciclo applicativo, indirizzi 0x01..0x7E inclusi, START/address/STOP,
   nessun byte dati o scrittura di registri. Il loop esistente ha periodo circa
   100 ms: lo scan dura circa 13 s piu il tempo dei probe, senza bloccare la task modem.
5. Log di ogni ACK e sintesi: `MAX17048 FOUND at 0x36` oppure `MAX17048 NOT FOUND`.
   FOUND indica ACK all'indirizzo atteso, non una verifica dell'identita del chip.
6. Dopo lo scan legge i livelli con gpio_get_level, senza pinMode, modifiche a
   pull-up o routing. Log `I2C lines: SDA=HIGH SCL=HIGH`, poi solo sui cambiamenti.
7. Campiona ogni 100 ms; 5 LOW consecutivi della stessa linea producono
   `I2C BUS POSSIBLY STUCK`, una volta per episodio. Tornare HIGH azzera la sequenza;
   LOW alternati su SDA/SCL non costituiscono una linea continuamente bloccata.

Non sono aggiunte recovery del bus, clock manuali, reset periferiche, nuove
recovery modem o scansioni periodiche. Un errore di inizializzazione non viene
ritentato automaticamente. Dopo lo scan rimangono solo letture GPIO passive.
L'inizializzazione e le transazioni ordinarie usano il driver Wire/ESP-IDF installato.

## Metriche e QCRDY

`I2cDiagnostics::instance().snapshot()` espone:

- i2c_scan_devices: indirizzi che hanno dato ACK;
- i2c_errors: init/conflitti o probe falliti diversi dal normale address NACK;
- i2c_timeouts: sottoinsieme degli errori di transazione, codice Wire 5;
- i2c_bus_stuck_events: episodi di almeno cinque campioni LOW;
- gpio_conflicts, initialized, scan_complete, max17048_found;
- sda_state, scl_state e sampled_ms dell'ultimo campione.

Gli address NACK (codice Wire 2) sono normali nello scan: non diventano 125 errori
se risponde un solo dispositivo. La sintesi dello scan stampa dispositivi/errori/timeout.

Il log QCRDY aggiunge, senza transazioni I2C nella ModemTask:

```text
... I2C_enabled=1; I2C_initialized=1; I2C_errors=0; SDA_state=HIGH; SCL_state=HIGH
```

I livelli sono l'ultimo campione del loop, non una misura simultanea al QCRDY.
Prima della fine dello scan, oppure se init/conflitto impediscono la misura,
valgono UNKNOWN. Lo snapshot viene copiato sotto uno spinlock breve, mai tenuto
durante Wire o logging. La sola task applicativa possiede Wire; ModemTask legge
esclusivamente la copia pubblicata. La logica cellulare, GNSS e QCRDY resta invariata.

## Confronto A/B

1. Compilare/caricare con true e registrare 5-10 minuti con `pio run -t seriallog`.
2. Conservare il file della sessione.
3. Compilare/caricare con false e ripetere nelle stesse condizioni di alimentazione/rete.
4. Confrontare conteggi/fasi QCRDY, errori I2C e livelli osservati.

Il codice non attribuisce a I2C la causa dei QCRDY: il confronto serve a raccogliere
evidenza. Non sono state effettuate prove sul dispositivo o upload automatici.

## Test

`powershell -NoProfile -ExecutionPolicy Bypass -File test/run_host_tests.ps1`

Include test I2C OFF (zero chiamate hardware), ON con MAX presente/assente,
NACK/errore/timeout, scan completo e one-shot, campioni HIGH/LOW e latch degli
eventi, LOW alternati, rollover dei timestamp, init fallita, routing GPIO gia
assegnato e conflitto LED15 simulato. I test del modem restano eseguiti con Debug
0/1; snapshot e reader QCRDY non eseguono operazioni Wire/GPIO.

La lettura dei livelli usa ingressi abilitati dal driver; vedere la documentazione
[GPIO ESP-IDF](https://docs.espressif.com/projects/esp-idf/en/v4.4.7/esp32s3/api-reference/peripherals/gpio.html).
