> Per la strategia attuale v5 vedere [led_status_v5.md](led_status_v5.md).
> Il seguito descrive la gestione LED precedente.

# WS2812B di stato

Un solo pixel a 800 kHz su GPIO38 (`board_pins::status_led`). L'audit dei sorgenti
non rileva altri utilizzatori di GPIO38. I2C usa GPIO15/16 e UART1 GPIO18/17.
Il driver Adafruit NeoPixel 1.15.5 esistente viene riutilizzato.

## Ordine dei colori e verifica fisica V2

`StatusLedService::tick()` restituisce sempre RGB semantico `0xRRGGBB`.
`status_led_driver::setColor(pixel, r, g, b)` mantiene lo stesso significato.
La configurazione dell'ordine sul filo e solo in `status_led_driver::pixel_type`:
ora `NEO_RGB + NEO_KHZ800`, prima `NEO_GRB + NEO_KHZ800`.
NeoPixel scrive i canali agli offset impostati da questa configurazione;
il backend RMT trasmette quei byte, senza un secondo riordino.

Prima: verde RGB `(0,38,0)` -> byte GRB `[38,0,0]`.
Dopo: verde RGB `(0,38,0)` -> byte RGB `[0,38,0]`.
Bianco e giallo non cambiano scambiando R/G: non bastano per verificare l'ordine.
Il comportamento reale segnalato (verde visualizzato rosso con NEO_GRB) indica
che il LED montato interpreta RGB. Questa e un'inferenza dalla prova sul device,
non una garanzia per ogni revisione/lotto WS2812B, normalmente GRB.
Waveshare conferma LED/GPIO38 ma non l'ordine dei byte nella pagina Arduino:
https://docs.waveshare.com/ESP32-S3-SIM7670G-4G/Arduino

Per la conferma fisica aggiungere temporaneamente sotto `build_flags` nel
`platformio.ini`, mantenendo tutti i flag esistenti:

```ini
    -DSTATUS_LED_COLOR_TEST=1
```

Compilare, flashare e riavviare. La task LED mostra RED -> GREEN -> BLUE ->
YELLOW -> CYAN -> WHITE, un secondo ciascuno, al 15%, con etichetta nel log SYS.
Dopo 6 secondi torna automaticamente allo stato corrente. Durante il test
esplicitamente abilitato la diagnostica possiede il pixel; gli stati ricevuti
e le scadenze overlay continuano ad aggiornarsi senza bloccare altre task.
Rimuovere il flag e ricompilare/flashare per il normale runtime: il default e 0.
Nessuna modifica alle tabelle RGB degli stati e nessuno scambio manuale R/G.

| Stato | Colore | Pattern | Intensita canale massimo |
| --- | --- | --- | --- |
| BOOTING | Blu | 600 ms acceso / 600 ms spento | 15% |
| WAITING_NETWORK | Giallo | 600 / 600 ms | 15% |
| NETWORK_READY | Ciano | Fisso | 15% |
| MQTT_CONNECTING | Ciano | 600 / 600 ms | 15% |
| OPERATIONAL | Verde | Fisso | 15% |
| RECOVERING | Arancione | 250 / 250 ms | 15% |
| ERROR | Rosso | 100 / 100 ms | 50% |

Overlay: publish riuscito bianco 80 ms al 40%, publish fallito rosso 120 ms al
40%, QCRDY rosso fisso 800 ms al 50%. Scaduto l'overlay si torna alla base corrente.
QCRDY attiva subito la base RECOVERING, mantenuta fino alla verifica della rete.
Se la rete viene gia riconfermata durante gli 800 ms, alla scadenza viene mostrato
lo stato piu recente, senza introdurre ritardi nella recovery.

La precedenza e ERROR > QCRDY > RECOVERING > MQTT_CONNECTING > WAITING_NETWORK >
NETWORK_READY > OPERATIONAL. Gli stati vengono risolti da fatti indipendenti:
assenza rete esclude gli stati MQTT; una rete pronta sostituisce l'attesa; MQTT
connesso sostituisce NETWORK_READY con OPERATIONAL. BOOTING precede l'attesa rete.
Gli overlay publish vengono ignorati durante ERROR, QCRDY e RECOVERING; quelli
gia presenti vengono eliminati all'ingresso in ERROR/RECOVERING.

## API StatusLedService

- `instance()`: singleton condiviso.
- `begin()`: inizializza il pixel e avvia la task StatusLed; restituisce false su errore.
- `onNetworkState(ModemState, ModemError, bool data_ready)`: fatti della macchina di rete.
- `onMqttState(MqttState)`: fatti della sessione MQTT.
- `setError(bool)`: errore applicativo fatale, con cancellazione esplicita.
- `notifyQcrdy(uint32_t now_ms)`.
- `notifyPublishSuccess(uint32_t now_ms)`.
- `notifyPublishFailure(uint32_t now_ms)`.
- `tick(uint32_t now_ms)`: scadenza overlay e colore RGB gia scalato per luminosita.
- `snapshot()`: copia sincronizzata di `base_state`, `temporary_overlay`, `overlay_expiration_ms`.

I timestamp devono usare lo stesso clock monotono FreeRTOS in millisecondi.
Il confronto delle scadenze gestisce il wrap uint32_t. Una task dedicata a bassa
priorita esegue il tick ogni 10 ms; scrive sul pixel solo se cambia il colore.
Nessun `delay()` e nessuna allocazione nel tick o nei metodi di notifica.
La libreria NeoPixel mantiene la propria gestione interna delle risorse RMT.
Le sezioni critiche proteggono solo lo stato; la trasmissione del pixel avviene
fuori dal lock e fuori dalle task modem/applicazione. API per task, non per ISR.

## Agganci

- `main.cpp`: avvio servizio; ERROR se non si riesce ad avviare ModemTask.
- `ModemManager::publish()`: inoltra stato/errori di rete e disponibilita dati
  verificata, escludendo le verifiche QCRDY ancora in corso. Non usa GNSS.
- `ModemManager::line()`: `notifyQcrdy(now)` alla ricezione della riga QCRDY,
  prima dell'invalidazione MQTT, cosi anche il publish interrotto non copre QCRDY.
- `MqttService::transition()`: inoltra le transizioni MQTT. I tentativi e la
  pulizia sessione mostrano MQTT_CONNECTING; il backoff con LTE disponibile
  mostra NETWORK_READY; gli errori di rete seguono il relativo stato di rete.
- `MqttPublisher::acknowledge()`: flash di successo solo dopo conferma publish.
  Anche un ACK relativo a un elemento gia rimosso da DROP OLDEST segnala il
  successo reale del messaggio trasmesso, senza rimuovere il successore.
- `MqttService::complete()`: notifica via publisher anche il successo del
  messaggio `online`, che non attraversa la coda.
- `MqttService::fail()/invalidate()`: notifica via publisher il publish fallito
  o interrotto, negli stessi rami che incrementano il contatore fallimenti.
  Accodamento e serializzazione non vengono confusi con la consegna MQTT.

## Sequenza esempio

BOOTING blu lampeggiante -> WAITING_NETWORK giallo lampeggiante -> DATA_READY
ciano fisso (anche nei 2000 ms di stabilizzazione MQTT esistenti) -> avvio
sessione MQTT ciano lampeggiante -> CONNECTED verde fisso -> publish confermato
bianco 80 ms -> verde.

QCRDY -> rosso fisso 800 ms -> recovery arancione lampeggiante -> rete verificata
ciano -> riconnessione MQTT ciano lampeggiante -> verde. ERROR ha sempre precedenza.

## Verifica

`test/status_led_service_test.cpp` controlla percorso boot/connesso, blink,
durate overlay, recovery, priorita, esclusione flash e wrap del clock.
`test/status_led_driver_test.cpp` usa il codice NeoPixel reale per verificare i
byte RGB/GRB, i sei colori, le durate e il ritorno automatico anche al wrap.
`test/run_status_led_tests.ps1` esegue i test LED e compila il driver host con
diagnostica abilitata e disabilitata. Non simula la forma d'onda sul GPIO.
Eseguire insieme alle regressioni con `test/run_host_tests.ps1` e compilare con
`platformio run`. La resa cromatica e la temporizzazione reale richiedono una
verifica sul dispositivo; i test host controllano la policy, non il segnale GPIO.
