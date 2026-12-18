# Revisione robustezza SIM7670G

La revisione conserva probing ERROR=400 ms / timeout=750 ms, flush UART iniziale,
grace CGDCONT di 350 ms, quiet window 900 ms con limite 5 s, polling e timeout
rete/aggancio, configurazioni one-shot e recovery NETOPEN. Nessun nuovo delay.

## Bug riprodotti e corretti

1. **Chiusura rete durante NETOPEN?**: payload `+NETOPEN: 1`, URC
   `NETWORK CLOSED` o `NETCLOSE`, poi `OK` potevano ripristinare DATI PRONTI con
   un dato ormai superato. La chiusura invalida il payload pendente nelle query
   normali, health e post-QCRDY. Un nuovo payload completo successivo alla chiusura
   rimane utilizzabile. Nessun cambiamento al comando asincrono NETOPEN.
2. **Deadline NETOPEN uguale a zero**: al rollover di uint32_t, `now + 30000`
   puo valere zero. Lo zero era anche il marcatore di timer disabilitato e faceva
   saltare la finestra di verifica. `open_verifying_` separa lo stato del timer dal
   timestamp; la finestra resta di 30 s e il polling di verifica resta di 3 s.

Entrambi i test di regressione fallivano prima della rispettiva correzione.

## Proprieta di concorrenza

- `run()` esegue ricezione, scadenze, `tick()` e pubblicazione in un'unica task.
  `line()`, `complete()` e i flag interni non sono modificati da altre task nel progetto.
- Le altre task inviano richieste con code FreeRTOS a capacita finita e invio
  non bloccante. `begin()` resta previsto una sola volta dal setup prima dei produttori.
- `publish()` e `snapshot()` copiano lo stato sotto la stessa sezione critica.
  Le task esterne non ricevono riferimenti ai buffer del parser o allo stato mutabile.
- Le URC non completano una query CEREG pendente. Una richiesta backend_up letta
  insieme a una perdita rete non puo riconfermare un backend quando i dati non sono pronti.
- I test pompano RX, deadline, tick e publish nello stesso ordine di `run()`;
  verificano snapshot e sequenza dei comandi, inclusi eventi frammentati/intercalati.

Non sono emersi ulteriori accessi concorrenti allo stato interno nel codice esaminato.
Gli stub host non simulano il pianificatore SMP, gli ISR o i lock reali ESP-IDF:
servono ancora prove prolungate sul dispositivo per validare quel comportamento.

## Sessioni e configurazioni one-shot

| Evento osservabile | Flag CEREG e socket |
|---|---|
| Nuova istanza dopo avvio/reset ESP32 | Inizialmente sconosciuti; normale verifica dello stato modem |
| NETOPEN gia aperto e verificato | Profilo socket utilizzabile, nessuna scrittura CSOCKSETPN |
| QCRDY, SIM rimossa/bloccata, perdita rete | Conservati |
| UART silenziosa, timeout, risincronizzazione, nuovo probing software | Conservati |
| CFUN=0 con ERROR o senza conferma | Conservati |
| CFUN=0 confermato con OK | Nuova sessione radio: flag azzerati |

CEREG è confermato solo da OK del set; il semplice salto del set con rete gia
registrata non dichiara falsamente configurato il reporting. Il profilo socket
distingue tentativo e conferma per non ripetere una scrittura dall'esito incerto.

Un riavvio hardware autonomo del modem senza reset ESP32 non ha qui un identificativo
univoco di sessione. QCRDY, da solo, continua correttamente a non essere considerato
prova di power cycle. Non vengono introdotte deduzioni o query aggiuntive.

## Timeout, retry e vie di uscita

Ogni transazione ha una deadline e la ricezione UART e limitata a 16 batch per ciclo.
Il probing termina entro 60 s in readiness o OFFLINE; la risincronizzazione fallita
tre volte riparte dal probing. La quiet window ha un limite di 5 s, subordinato al
comando pendente, alla pausa minima di sicurezza e al limite fra verifiche successive.
Ricerca rete e aggancio persistenti portano ai recovery COPS/CFUN esistenti, con
cooldown radio di 10 minuti. NETOPEN ha quattro tentativi per serie, seguiti da
verifica finale: servizio aperto conferma il recupero, servizio chiuso porta a
data_open_exhausted/OFFLINE.

SIM non pronta e modem indisponibile mantengono intenzionalmente la supervisione
con attese e backoff limitato a 300 s: non sono loop bloccanti e il ritorno della
condizione esterna permette di riprendere. Non viene introdotta una nuova politica
di arresto definitivo per questi stati. I test hanno un limite di passi e verificano
sia l'uscita dal tentativo fallito sia la ripresa quando il modem torna disponibile.

## Copertura eseguibile

Le funzioni sono nelle suite `test/modem_manager_test.cpp` e
`test/modem_robustness_test.cpp`.

| Scenario | Test principali |
|---|---|
| Cold boot normale e con URC di startup | startup, adaptiveColdBoot |
| Reset ESP32 con modem alimentato / NETOPEN aperto | initialUartSynchronization, socketAlreadyOpenAndSessionLifetime |
| Primo AT ERROR, timeout, OK immediato | startupProbe, probingTimeoutAndOperationalErrors |
| QCRDY multipli | qcrdyVerification, qcrdyMissingTerminalAndStorm |
| CPIN READY / SMS DONE durante settling e hard limit | settlingQuietWindowAndHardLimit, adaptiveColdBoot |
| SIM assente, PIN, non pronta, reinserimento e GNSS deferito fino a dati stabili | simUnavailableAndRecovery |
| CEREG=2 persistente | recovery, sessionFlagsRequireConfirmedChange |
| CEREG=3 persistente e diagnostica una volta | registrationDeniedHasDiagnosticAndExit |
| CEREG=5 roaming e wakeup da URC | ceregUrcWakeup, networkLossAndRecovery |
| CGATT=0 persistente e cooldown radio | radioDisabledAndAttachTimeout |
| NETOPEN fallisce, poi recupera | netopenFailureThenRecovery |
| Perdita rete dopo DATI PRONTI e backend_up concorrente | networkLossAndRecovery |
| Modem non risponde, OFFLINE, successivo recupero | unresponsiveModemHasBoundedExit |
| Retry exhaustion e successo verificato all'ultimo tentativo | socketProfileFailureAndRetryExhaustion |
| Configurazioni conservate o azzerate solo con cambio sessione confermato | sessionFlagsRequireConfirmedChange, ceregReportingSession |
| Chiusura rete fra payload e OK, su tutte le query NETOPEN | closedUrcInvalidatesPendingQuery |
| Rollover clock e deadline NETOPEN zero | wraparoundAndFragmentedUrc, netopenVerificationDeadlineCanWrapToZero |

Eseguire `powershell -NoProfile -ExecutionPolicy Bypass -File test/run_host_tests.ps1`.
Il runner compila con C++11, Wall/Wextra/Werror ed esegue entrambe le suite modem
con APP_DEBUG_LOGS=0 e 1, oltre ai test del protocollo. I log non alterano gli esiti.
Le asserzioni comuni controllano anche che DATI PRONTI richieda modem/SIM/rete/aggancio
e che il backend connesso richieda dati pronti. Nessuna nuova stampa periodica nel firmware.
