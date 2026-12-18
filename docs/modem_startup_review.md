# Startup AT, settling e GNSS

## Verifica prima delle modifiche

Nel commit e73f41c GnssService non scrive o legge UART e non crea una seconda task
AT. Tutte le trasmissioni, risposte, parser e completion sono gia nella ModemTask.
Il gate esistente impedisce scheduling GNSS prima dell'AT-ready. L'inizializzazione
del servizio e gia in run(), non nel chiamante di xTaskCreate: quella precedente
possibilita di accesso concorrente e gia corretta nel commit di partenza.

La regressione riproducibile e il percorso QCRDY durante probing: veniva ignorato,
lasciando proseguire i retry mentre il modem emetteva eventi di startup. I log non
dimostrano due trasmettitori AT contemporanei. Frammenti di startup, overflow e
errori fisici UART non possono essere distinti definitivamente con le sole righe
testuali disponibili; il buffer e il baud rate non sono stati alterati.

## Modifica circoscritta

- QCRDY durante probing o BOOTING avvia MODEM_SETTLING. Il comando corrente viene
  chiuso come interrotto, senza incrementare retry AT o timeout. I QCRDY successivi
  aggiornano solo l'attivita e non avviano recovery annidati.
- QCRDY, +CPIN: READY e SMS DONE rinnovano una quiet window di 1200 ms. Il massimo
  e 10 s dal primo QCRDY. La deadline del ciclo di probing resta 60 s: nessun rinnovo
  per i messaggi ripetuti. Una nuova verifica dopo readiness persa durante BOOTING
  apre un nuovo ciclo di probing limitato, non un reset hardware.
- Alla quiete/massimo: flush RX e parser, drain di 75 ms tramite tick e secondo
  flush. Nel frattempo si continua a ricevere. Un nuovo evento durante il drain
  riapre il settling solo se il limite massimo non e gia trascorso.
- Frammenti non validi ed errori del driver sono scartati senza Warning ripetitivi
  solo in questa finestra iniziale. Gli URC completi continuano ad aggiornare lo
  stato. Fuori dal settling il parser e il trattamento di ERROR restano rigorosi.
- ERROR esplicito al nuovo AT usa ancora 400 ms; timeout usa 750 ms. Se non arriva
  QCRDY non viene introdotto alcun nuovo delay. Il flush iniziale di 100 ms resta.
- La recovery radio CFUN gia iniziata resta serializzata e viene completata:
  un QCRDY non interrompe la sequenza rischiando di lasciare la radio disabilitata.

CGDCONT PARTIAL_SUCCESS/grace 350 ms, quiet window di rete 900 ms / massimo 5 s,
APN, CEREG, CGATT, CSOCKSETPN e NETOPEN non cambiano.

## Ownership e source of truth

ModemManager::modemStable() deriva la disponibilita da stato della state machine,
readiness AT, probing/settling, QCRDY pendenti, verifica, quarantena e sincronizzazione.
Una whitelist ammette SIM_WAIT, CONFIGURING, NETWORK_WAIT, PACKET_WAIT, DATA_OPEN e
ONLINE solo se l'interfaccia e effettivamente pronta; OFFLINE, BOOTING, SETTLING e
RECOVERY non rappresentano un'interfaccia stabile neppure con modem_ready obsoleto.
La successiva revisione diagnostica restringe il gate GNSS oltre `modemStable()`:
solo ONLINE con SIM, CEREG 1/5, CGATT e NETOPEN verificati, dopo 1500 ms continui.
SIM_WAIT e gli altri stati di ricerca/configurazione non possono piu avviare GNSS.

Lo snapshot espone at_stable/isAtStable(). GNSS usa lo stato vivo nella stessa task;
send() rivalida `gnssAllowed(now)` subito prima del TX, oltre allo scheduling.
Il servizio sospeso dimentica lo stato di alimentazione e riprende da CGNSSPWR?.
Il Debug `GNSS query deferred: modem not stable` viene emesso una volta per periodo
di indisponibilita, non a ogni tick.
La finestra usa timestamp uint32 con gestione rollover, annullata su invalidazione
dati, QCRDY o perdita dei prerequisiti. Polling diagnostico a 2 s; vedere gnss_service.md.

active_ possiede l'intera transazione, inclusi buffer, parsing, deadline e terminale.
send() rifiuta sovrapposizioni e trasmissioni durante settling. Un comando GNSS
interrotto da QCRDY non puo pubblicare un fix o una conferma di alimentazione: il
canale resta posseduto fino al terminale/deadline, poi procede la verifica modem.
Non c'e un mutex limitato alla sola scrittura UART e non ci sono callback che
possano completare una transazione da altre task. Un futuro servizio MQTT dovra
usare richieste verso lo stesso owner, senza un parser o accesso UART autonomi.

## Terminali ritardati e limite della correlazione AT

Ogni TX ha un ID monotono interno, esposto nei log e nell'ultimo risultato. Un
comando interrotto non mantiene un contesto attivo. OK/ERROR senza transazione
attiva sono orfani e vengono scartati; gli altri terminali nello stesso batch RX
non possono completare il comando successivo, che viene inviato solo da tick.
Settling, drain e le pause di risincronizzazione esistenti isolano i residui prima
del riutilizzo del canale. Nessuna deduzione di successo dagli URC viene introdotta.

Il protocollo AT qui non include un ID nella risposta ERROR/OK. Un terminale
arbitrariamente tardivo che arrivasse *dopo* il TX di un nuovo comando non e
identificabile con certezza dal solo ID locale. Non viene finta una correlazione
che il modem non fornisce, ne vengono ignorati ERROR validi della nuova transazione.
Una garanzia assoluta richiederebbe un riferimento sul filo, ad esempio echo
obbligatorio o supporto modem, estraneo ai comandi e alle impostazioni conservate.

## Test

test/modem_startup_test.cpp usa il ciclo reale RX -> scadenza -> tick -> publish,
abilita GNSS ed esegue le seguenti sequenze con controllo dei TX e delle generazioni:

| Scenari richiesti | Test |
|---|---|
| 1-4: primo/secondo AT, QCRDY ripetuti, CPIN/SMS, resume | qcrdyOnFirstOrSecondAt |
| 5-8: nessun TX, quiet rinnovata, limite 10 s, flush/drain | hardLimitAndDrainRestart, qcrdyOnFirstOrSecondAt |
| 9: ERROR orfani, batch RX con piu terminali, isolamento durante drain | qcrdyOnFirstOrSecondAt, gnssInterruptedAndSerialized |
| 10-12: nessun GNSS negli stati instabili, start solo stabile | gnssRequiresStableState, qcrdyBeforeAtOrDuringBootConfiguration |
| 13-14: QCRDY durante CGPSINFO e nessuna sovrapposizione | gnssInterruptedAndSerialized |
| 15-16: frammenti senza spam, parser rigoroso dopo resume | fragmentsAndTimeoutAfterResume |
| 17-19: cold boot, reset ESP32 con modem acceso, nessun delay senza QCRDY | coldBootWithGnssAndPendingTimeout, warmBootWithoutExtraDelay |
| 20: release dopo timeout GNSS, hard limit e deadline probing | coldBootWithGnssAndPendingTimeout, hardLimitAndDrainRestart |

Restano le suite modem, robustezza e GNSS/telemetria, inclusi test con lettori
concorrenti degli snapshot GNSS. Il runner esegue le tre suite modem con Debug 0/1.
Le prove host non simulano livelli elettrici UART, ISR o scheduling SMP del dispositivo;
il log reale va riverificato sul modem, senza attribuire al GNSS cause non dimostrate.
