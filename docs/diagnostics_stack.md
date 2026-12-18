# Stack Diagnostics: overflow al primo summary

## Causa verificata

Il dump fornito segnala `Stack canary watchpoint triggered (Diagnostics)`
durante il primo summary a circa 60 secondi.
Il SHA256 dell'ELF precedente è
`c8b3835493624a9fe4f5d9d6bff9591a7f1cd2f14f69b9939152106beb64b70a`:
il prefisso coincide con `ELF file SHA256: c8b3835493624a9f` del panic.
L'ELF è stato conservato prima della build in `.pio/diagnostics_stack/before.elf`.

Decodifica con `xtensa-esp32s3-elf-addr2line -pfiaC -e before.elf`:

| PC del backtrace | Funzione |
|---|---|
| 0x42004ab5 | diagnostic_task, main.cpp:34 nel build precedente |
| 0x42002ece | Logger::tick, diagnostic_logger.cpp:14 |
| 0x420026ba | Logger::summary, diagnostic_logger.cpp:20: stampa del banner |
| 0x4201c4c3 / 0x4201c42e | wrapper esp_log_write / esp_log_writev |
| 0x42038345 / 0x4202ccfd / 0x4202cb87 | esp_log_writev / vprintf / _vfprintf_r |
| 0x42033f99 .. 0x42018e7d | flush/write stdio, esp_vfs_write |
| 0x420191f9 / 0x4201a1bd | console_write / uart_write della console |
| 0x403793b9 .. 0x4037d9e4 | rilascio lock ricorsivo newlib e mutex FreeRTOS |
| 0x4037e31c (PC registro 0x4037e31f) | xPortEnterCriticalTimeout, spinlock_acquire, compare_and_set_native |

La watchpoint scatta entrando nella sezione critica durante il rilascio del
mutex della console. È l'esaurimento dello stack del chiamante Diagnostics
durante il logging del banner; il punto di arresto nel lock non identifica
un difetto del modem o del mutex. La stampa visibile del banner non implica
che la chiamata di logging fosse già ritornata.

## Consumo statico e fix

Dimensioni ottenute dal DWARF dell'ELF ESP32-S3, non dalle dimensioni host:

- CachedState: 1400 byte, incluso ModemSnapshot 872, MqttSnapshot 152,
  GnssMetrics 192, GnssSnapshot 120 byte.
- HistorySnapshot: 1184 byte, incluso l'array di 20 transazioni.
- Buffer char del summary: complessivamente 160 byte; sono piccoli e restano
  locali. Nessun grande buffer di formattazione è stato aggiunto.
- `snprintf` e il logger ESP-IDF/newlib usano ulteriore stack nelle chiamate
  annidate. Non si cambia il formato o la frequenza dei dati operativi.

Frame rilevati con `objdump -dC`, istruzioni Xtensa `entry a1, size`:

| Funzione | Prima | Dopo |
|---|---:|---:|
| diagnostic_task | 2528 | 1104 |
| Logger::summary | 1584 | 400 |
| Logger::logIncidentSnapshot | 1296 | 128 |

Solo task + summary occupavano 4112 byte prima di entrare nel logging;
ora occupano 1504 byte. Questi numeri descrivono i frame compilati, non un
high-water mark runtime né il consumo completo della catena newlib/RTOS.

- Stack task aumentato da **6144 a 10240 byte**.
- CachedState reso statico nella sola Diagnostics task.
- HistorySnapshot spostato nel Logger globale già esistente, riusato da summary
  e incidenti. `History::snapshotInto()` copia direttamente nella destinazione
  sotto lo stesso lock dello snapshot originale, senza una struct temporanea.
- Nessuna allocazione dinamica aggiunta nell'hot path. I temporanei degli
  snapshot dei servizi rimangono nel frame di campionamento, ora ridotto.
- Logger non reentrante: un solo consumer Diagnostics, come prima. Logger
  distinti hanno buffer distinti. Nessun lock mantenuto durante la stampa.

## High-water mark e warning

`Logger::tick()` chiama `uxTaskGetStackHighWaterMark(nullptr)` dopo l'output:
il valore comprende il picco del summary o dell'incidente appena stampato.
Il log al summary è:

```text
SYS: Diagnostics stack_hwm=<N> bytes stack_size=10240
```

Nell'ESP-IDF incluso nel progetto l'API restituisce **byte**, non word:
non viene moltiplicato il valore per quattro. È il minimo libero nel boot,
non lo spazio libero istantaneo. Sotto **2048 byte** si stampa una sola warning
per Logger/boot; il controllo resta attivo anche tra i summary e dopo incidenti.
La cadenza Diagnostics (100 ms) e summary (60 s) resta invariata.

## Verifica

- Build firmware ESP32-S3: SUCCESS.
- Test diagnostica con APP_LOG_LEVEL=0, 1, 2: superati, inclusi summary a
  60/120/180 s simulati, watermark, soglia esatta e warning senza ripetizioni.
- Test QCRDY storm/incidenti: superati. `git diff --check`: nessun errore.
- I valori HWM dei test host sono simulati e non costituiscono misure ESP32.
- Misura HWM fisica e assenza reboot a 60/120/180 s: in attesa del dispositivo.
  COM3 inizialmente enumerata come CH343 non si apriva (Windows errore 2);
  una successiva enumerazione non mostrava porte seriali.

File interessati dal solo fix stack: src/main.cpp, include/diagnostic_logger.h,
src/diagnostic_logger.cpp, include/diagnostic_history.h,
test/host/freertos/task.h, test/diagnostic_logger_test.cpp e questo documento.
