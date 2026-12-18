# Log seriali su PC

Dal terminale PlatformIO nella root del progetto:

```powershell
pio run -t seriallog
```

Il target usa il Python di PlatformIO (pyserial e gia incluso), non compila/carica
il firmware e non sostituisce `pio device monitor`. Nei Project Tasks di VS Code
e disponibile il target **Serial log**. Il monitor normale continua a funzionare
come prima e non acquisisce automaticamente questa registrazione: per salvarla
usare il target `seriallog` o lo script seguente. Una sola applicazione puo aprire
la stessa COM: chiudere il monitor normale prima di avviare il logger.

Comando diretto dalla root del progetto:

```powershell
python tools/serial_logger.py
python tools/serial_logger.py --port COM3 --baud 115200 --timestamps
python tools/serial_logger.py -e esp32-s3-devkitc-1 --no-timestamps
```

Lo script legge `monitor_port`, `monitor_speed`, `monitor_dtr`, `monitor_rts`
dall'ambiente selezionato in `platformio.ini`; in assenza di `-e` usa il primo
`default_envs` (o il primo ambiente disponibile). Gli argomenti CLI hanno precedenza.
Nel Python di PlatformIO vengono risolti anche inheritance e interpolazioni.
Il lettore INI standalone supporta configurazioni semplici e `[env]` condiviso;
per `extends`, `extra_configs` e `${...}` richiede esplicitamente il Python PlatformIO.

Se `monitor_port` manca usa lo stesso rilevatore del monitor PlatformIO senza
aprire porte di prova. Senza PlatformIO prova i dispositivi ESP32/USB seriale
enumerati da pyserial; con piu candidati richiede una porta esplicita.
Se non trova porte usa COM3 come fallback. Baud predefinito 115200, formato sempre
8N1 senza flow control. COM3, COM4 e COM10+ sono passate direttamente a pyserial.
RTS/DTR sono disattivati prima dell'apertura, salvo configurazione esplicita;
non vengono inviati comandi o sequenze di reset all'ESP32.

Configurazione progetto aggiunta:

```ini
extra_scripts = tools/seriallog_target.py
custom_seriallog_timestamps = no
```

Cambiare l'ultima opzione in `yes` per i timestamp PC anche tramite il target.
La porta puo essere fissata, se necessario, senza cambiare lo script:

```ini
monitor_port = COM3
monitor_speed = 115200
```

All'avvio vengono stampati porta, baud e percorso assoluto. Esempio file:

```text
logs/serial_2026-10-16_00-55-12.log
```

Con timestamp abilitati:

```text
[2026-10-16 00:55:12.345] I (11339) MODEM: APERTURA SERVIZIO DATI -> DATI PRONTI
```

Il timestamp e l'ora locale del PC al primo frammento della riga, non l'ora del
modem. Senza timestamp il file conserva esattamente i byte seriali, inclusi CR/LF,
UTF-8, byte non decodificabili e righe incomplete. Con timestamp vengono aggiunti
solo i prefissi; non vengono normalizzati i terminatori. Console e file ricevono
gli stessi byte del flusso, senza attendere una riga completa.

Ogni avvio crea un file con apertura esclusiva: sessioni nello stesso secondo
usano `_01`, `_02`, ecc., senza sovrascrivere file esistenti. Letture al massimo
di 512 byte, flush di file e console a ogni blocco, timeout di lettura 200 ms.
CTRL+C chiude seriale e file e stampa `Log saved to: <path>`. Le disconnessioni
mantengono il medesimo file aperto e tentano di riconnettersi ogni secondo;
in autodetect, se disponibile, l'identita USB permette di seguire la stessa scheda
anche se cambia COM, evitando di passare a un'altra scheda collegata.

Errori di apertura/lettura/chiusura e reconnect sono su **stderr**, separati dai
byte ESP32: non vengono aggiunte righe diagnostiche artificiali nel `.log`.
Gli errori del file o del terminale fermano il logger con uscita non zero;
non vengono confusi con disconnessioni seriali. Il flush protegge dall'interruzione
normale del processo; non garantisce dati ancora in transito durante uno scollegamento
USB o un arresto forzato del PC. `logs/` e ignorata da Git, salvo `.gitkeep`.

## Python e dipendenze

Se il Python chiamato con `python` non ha pyserial, lo script cerca e riavvia se
stesso con il Python PlatformIO in `~/.platformio/penv` (o `PLATFORMIO_CORE_DIR`).
Per usarlo esplicitamente su questo PC:

```powershell
& "$env:USERPROFILE\.platformio\penv\Scripts\python.exe" tools/serial_logger.py --timestamps
```

In un Python standalone l'unica dipendenza necessaria e:

```powershell
python -m pip install pyserial
```

## Verifica

```powershell
& "$env:USERPROFILE\.platformio\penv\Scripts\python.exe" -B -m unittest discover -s test -p test_serial_logger.py -v
pio run --list-targets
```

I test usano trasporti simulati: COM3/8N1, console e file identici, timestamp e
CR/LF frammentati, righe lunghe, CTRL+C durante lettura/apertura/retry, porta
occupata, disconnessione e reconnect, chiusura fallita, cambio COM, directory
automatica e collisioni tra sessioni. Non aprono una COM fisica e non resettano
la scheda. La prova hardware finale consiste nell'avviare `seriallog`, osservare
il terminale e interrompere con CTRL+C, controllando poi il percorso stampato.

Il target usa l'API ufficiale PlatformIO
[AddCustomTarget](https://docs.platformio.org/en/latest/scripting/custom_targets.html)
con dipendenze vuote.
