# MCP2515 INT GPIO9 e analisi separata dello stack loopTask

## Configurazione corrente e cablaggio

`include/can_int_pin.h` è l'unico punto di assegnazione: valore predefinito
`WAVECAR_CAN_INT_GPIO=GPIO_NUM_9`. INPUT con pull-up, active-low,
`GPIO_INTR_NEGEDGE` (valore 2 nell'SDK installato). Una static_assert verifica
anche la corrispondenza con `FALLING`. ISR, rimozione handler, lettura livello,
mascheramento, W1TC, riarmo, mux, GPIO matrix e diagnostica usano questa costante.
Il probe diretto richiede un pin del banco 0 (0..31).

Spostare **soltanto INT MCP2515 da GPIO8 a GPIO9**. SPI rimane GPIO4/5/6/7,
UART1 GPIO18/17, I2C GPIO15/16. Nessun cambiamento a partizioni o modalità CAN:
MCP2515 resta LISTEN_ONLY. Nessuna funzione CAN di produzione configura o legge
GPIO8. Nei test il bit GPIO8 è intenzionalmente un altro pin da preservare
durante W1TC; nei documenti precedenti resta come riferimento storico.

GPIO9 **è condiviso con CAM Y4**, secondo il
[pinout ufficiale Waveshare V2](https://docs.waveshare.net/ESP32-S3-SIM7670G-4G/Arduino/).
Non è quindi disponibile contemporaneamente alla camera. L'utente ha confermato
camera scollegata e DIP CAM OFF: mantenere tale configurazione. Il firmware non
inizializza la camera né cambia altri pin per aggirare il conflitto. La migrazione
non dimostra la causa elettrica degli impulsi osservati sul precedente GPIO8.

Avvio atteso: `INT configured GPIO9 active_low=1 pullup=1`. CAN-IRQ riporta
`gpio=9`, CAN-SCHED `int_gpio=9`; restano `valid`, `unbacked`, `polled_rx`,
`recovery`, raw GPIO/status e watermark/IDLE0. Rimangono polling adattivo e budget
di fairness, senza debounce temporale e senza disabilitare permanentemente IRQ.

Il diagnostico isolato si compila con `pio run -e can-int-diagnostic`; usa lo
stesso pin e probe, senza SPI/modem/Driving. Con INT scollegato e pin libero:

| Fase | Esperimento | Attesa su pad stabile HIGH |
| --- | --- | --- |
| A, 0..10 s | IRQ continuo | nessun callback |
| B, 10..20 s | mask/rearm ogni 8 ms | nessun callback |
| C, 20..30 s | IRQ continuo, una W1TS dichiarata a 20,1 s | un callback HIGH software |
| D, oltre 30 s | IRQ continuo ripristinato | nessun altro callback |

Solo la build isolata contiene l'iniezione W1TS. Un fronte elettrico LOW deve
essere distinto dall'iniezione HIGH tramite raw input/status; un impulso molto
breve può essere già risalito prima della ISR e richiede un oscilloscopio.

## Panic loopTask: evidenze e correzione

È stato trovato e conservato l'ELF esatto del panic, SHA256
`d67eaa9925fe46895a07f5c62d9c91b2f35c38b166d4e90e0566aef7adeadcba`,
in `.pio/gpio9_stack_audit/affected_d67eaa99.elf`.

| PC fornito | Decodifica sull'ELF corrispondente |
| --- | --- |
| 0x4037e3c8 | compare_and_set_native / spinlock_acquire / xPortEnterCriticalTimeout |
| 0x4037cc9d | vPortEnterCritical in vTaskSwitchContext |
| 0x4037b578 | _frxt_dispatch |
| 0x4037b56e | _frxt_int_exit |

Questi indirizzi indicano il rilevamento durante il cambio di contesto, non la
funzione applicativa che ha esaurito lo stack o scritto fuori limite. Il valore
`0xa5a5a5a5` e il backtrace corrotto impediscono tale attribuzione definitiva.

L'audit del disassemblato ha però individuato un rischio concreto sul percorso
v5: array locale encoder da 4096 byte sovrapposto alle strutture locali del
produttore e ai frame di protobuf, logging e sistema. Lo stack SDK di loopTask è
8192 byte e resta invariato. Misure dei prologhi dell'ELF precedente e dei report
`-fstack-usage` della nuova build:

| Frame compilato | Prima | Dopo |
| --- | ---: | ---: |
| loop() (application_process inlined) | 2032 B | 1328 B |
| MqttPublisher::telemetry(V5) | 4256 B | 160 B |
| Somma dei due frame durante la chiamata | 6288 B | 1488 B |

Questa somma non è il massimo di tutta la catena. La riduzione è di **4800 byte**
sul percorso v5; altre chiamate richiedono ancora spazio.

L'encoder ora misura il protobuf congelato, alloca esattamente il payload in
PSRAM e codifica direttamente nel blocco posseduto dalla coda esistente.
`enqueueOwned` trasferisce la proprietà senza seconda copia; ogni errore libera
il blocco. Lo stream resta limitato anche se un callback cambia dimensione fra
i due passaggi. Le snapshot network/MQTT sono cache statiche del solo produttore.
Nessun nuovo task, client MQTT, gestore UART, buffer flash o modifica wire.
Le snapshot CAN restano congelate e i callback devono essere deterministici.

Log `loopTask stack_hwm=... bytes` ogni secondo nei primi 15 s, poi ogni 60 s.
La riduzione dei frame corregge il rischio individuato; **l'esatta origine della
scrittura che causò quel panic non è dimostrabile dal solo backtrace fornito**.
Occorre verificare sul dispositivo il margine residuo sotto carico e l'assenza
di ulteriori panic, senza attribuire la correzione allo spostamento del GPIO.

## Verifiche riproducibili

```powershell
$env:PLATFORMIO_CORE_DIR = Join-Path (Get-Location) '.pio/pio-core'
$env:PLATFORMIO_BUILD_DIR = Join-Path (Get-Location) '.pio/gpio9_stack_verified'
& "$env:USERPROFILE/.platformio/penv/Scripts/python.exe" -m platformio run -e esp32-s3-devkitc-1 -e can-int-diagnostic
powershell -NoProfile -ExecutionPolicy Bypass -File test/run_host_tests.ps1
```

La suite CAN verifica IRQ HIGH/LOW/spurii, recupero, overflow, starvation,
traffico realistico, matrice/mux, bit estranei preservati e 10000 riarmi puliti.
Esegue inoltre la stessa implementazione con override GPIO10 per verificare che
non esistano accessi residui fissi a GPIO9. Il test GPIO8 è soltanto una sentinella
negativa: non deve essere modificato. I test MQTT verificano encoding v5 bounded,
un solo blocco PSRAM, allocazione fallita, callback incoerente senza overrun,
free su ACK/drop/distruzione, offline/retry/QoS0 e priorità Driving.
`test_loop_stack_budget.py` verifica i frame target reali: loop <=1536 B,
encoder v5 <=512 B; non sostituisce una misura runtime dello stack.

Validare fisicamente prima a bus inattivo, poi con traffico reale e pressione
MQTT: startup GPIO9, LISTEN_ONLY, idle0 crescente, watermark loopTask stabile,
frame/overflow/polled_rx coerenti e assenza di riavvii oltre il primo minuto.
Se permangono impulsi non giustificati, confrontare oscilloscopio e raw probe
sul nuovo pin: la migrazione non costituisce una prova della loro scomparsa.

Le 23 categorie Driving, telemetria v5, GNSS, MQTT QoS0 e code RAM/PSRAM sono
preservati. Limiti Driving invariati: 512 pacchetti / 512 KiB, riserva riepiloghi
32 pacchetti / 35328 byte, payload massimo 1100 byte. La RAM va persa al riavvio.
Nessun flash, erase o cambio di partizioni eseguito.

## File e risultati della verifica del 2026-11-01

- Configurazione/IRQ: `include/can_int_pin.h`, `include/can_int_irq_evidence.h`,
  `include/can_int_irq_probe.h`, `include/mcp2515_spi_test.h`,
  `src/mcp2515_spi_test.cpp`. I due header `gpio8_irq_*` sono rinominati.
- Esperimento isolato: `src/can_int_diagnostic.cpp`, `platformio.ini`,
  `test/can_int_diagnostic_test.cpp`, `test/can_int_host/`; sostituiscono i nomi
  `gpio8_diagnostic`/`gpio8_host`.
- Stack e proprietà payload: `src/main.cpp`, `include/mqtt_publisher.h`,
  `src/mqtt_publisher.cpp`, `test/mqtt_queue_psram_test.cpp`.
- Test target/fixture: `test/mcp2515_service_test.cpp`, `test/can_host/Arduino.h`,
  `test/can_host/driver/gpio.h`, `test/can_host/hal/gpio_types.h`,
  `test/can_host/soc/{gpio_struct.h,io_mux_reg.h,gpio_periph.h}`,
  `test/run_can_tests.ps1`, `test/run_host_tests.ps1`,
  `test/test_loop_stack_budget.py`.
- Documentazione: questo rapporto e richiami aggiornati in `can_rx.md`,
  `can_interrupt_storm.md`,
  `gpio8_disconnected_diagnosis.md`, `can_driving_load.md`.

Entrambi gli ambienti PlatformIO compilati con SUCCESS:

| Ambiente | RAM statica | Flash |
| --- | ---: | ---: |
| esp32-s3-devkitc-1 | 212368 B (64,8%) | 420305 B (12,6%) |
| can-int-diagnostic | 18780 B (5,7%) | 271909 B (8,1%) |

ELF produzione: `.pio/gpio9_stack_verified/esp32-s3-devkitc-1/firmware.elf`,
SHA256 `8c6c23874f7af42d2c938b5398fde62380ec063724ebd101f66fe3445423b31b`.
Log: `.pio/gpio9_stack_build.log` e `.pio/gpio9_stack_host.log`.
Suite host completa superata: Driving (23 categorie, runtime, replay, code),
CAN (8 configurazioni tick/IRQ/log, override GPIO10, diagnostico isolato,
telemetria), PSRAM/MQTT, protocollo, LED, QCRDY, modem/network debug OFF/ON,
I2C, GNSS, diagnostica ai tre livelli e partizioni originali.
Il controllo dei frame stack aggiunto al runner è stato eseguito anche
separatamente sulla stessa build ed è passato (1328/160 byte).
Verificati inoltre layout originale delle partizioni e regressione dei frame
stack. Queste verifiche non effettuano collegamenti hardware né upload.
