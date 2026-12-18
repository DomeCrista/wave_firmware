# Passive MCP2515 RX and arbitrary raw telemetry v5

> Configurazione corrente: INT su **GPIO9**, costante unica e diagnostico
> `can-int-diagnostic`. Vedere [migrazione GPIO9 e analisi stack](can_int_gpio9_stack.md).
> I riferimenti GPIO8 nelle prove precedenti sono storici.

SPI uses GPIO4/5/6/7 in mode 0 at **8 MHz**, exclusively for MCP2515.
This matches wave_backend and the MCP2515's maximum SPI clock;
signal integrity and reception still need validation on the actual hardware.
The validated timing stays CNF1=0x00, CNF2=0x91, CNF3=0x01 for an 8 MHz
oscillator and 500 kbit/s. The service only requests Configuration or Listen-Only.
There is no public TX or raw register-write API; private write/bit-modify guards
reject TX registers, TX interrupt enables, and other operation modes.

`runMcp2515SpiTest()` retains the startup health check and now starts `CanRx`
(priority 3, 4096-byte stack). After initialization only this task owns SPI.
GPIO9 remains INPUT_PULLUP, active-low, falling-edge. Its ISR only sends a
counted task notification and requests scheduling of the awakened receiver.
Neither the application loop nor telemetry encoding performs SPI.

RXB0/RXB1 accept all messages, with RXB0 rollover enabled. `READ RX BUFFER`
(0x90/0x94) reads its header and all data payloads, standard or extended.
RTR preserves header metadata without reading a payload. The instruction automatically releases its RXnIF at CS
HIGH. Firmware does not clear that RX flag a second time. It rechecks CANINTF
and EFLG, including while INT stays LOW, so one notification can drain many
frames. RXB1 flags are refreshed immediately after reading RXB0, so an older
rollover frame that arrived during that read is drained before a newer RXB0
refill of the same ID. Runtime BIT MODIFY only clears observed EFLG overflow bits and ERRIF.
No runtime whole-register CANINTF write can erase a new RX flag.

Normal RX has no per-frame delay, heap allocation, encoding or MQTT operation.
The task polls on a short notification timeout as a fallback for missed edges
or an unconnected INT. A still-saturated 32-pass batch yields one scheduler tick
before continuing without waiting for a new edge, allowing idle/watchdog and
other work to progress under permanent overload. Throughput and actual losses
must still be measured on the vehicle: two hardware buffers and 8 MHz SPI cannot
guarantee lossless reception of every possible fully saturated 500 kbit/s bus.

`CanRawStore` now retains the latest frame for each `(extended, can_id)` in a
fixed-capacity hash table, without an ID whitelist. Standard/extended numeric
collisions remain distinct; RTR replaces the corresponding key with empty data
and its requested DLC. A coherent snapshot is copied every second,
then encoded outside the CAN lock into **TelemetryEnvelopeV5** parts of at most
the negotiated byte budget. All parts of a new coherent epoch are queued every
second, with current GNSS/network context.

See the firmware sources for memory sizing, capacity
policy, distinct-ID metrics, timestamps, batching, UART budget, backend contract,
verification results and rollout. Legacy v4 descriptors are retained; the
application now emits v5 and needs a v5-capable backend.

An overflow clears the observed bits, warns at most once per 10 seconds, and
continues reception. Mode loss disables CAN and resets it to Configuration;
there is no Normal-mode fallback or device reboot. Without a CAN bus, one empty CAN part is emitted with GNSS/network context. A LOW electrical line with no enabled
pending flag warns without inventing frames or resetting the controller.

The existing 60 s CAN summary now includes SPI frequency, RX/classification
counters, read errors, overflows, observed IDs and INT counters. Normal logging
does not print frames. Optional `-DAPP_LOG_LEVEL=1 -DCAN_RX_LOG_FRAMES=1` enables
at most one stored frame log per second. Rising edges are sampled in the
RX task; only falling edges generate interrupts.

Run `powershell -NoProfile -ExecutionPolicy Bypass -File test/run_can_tests.ps1`.
Tests cover the real SPI command path with a register/buffer emulator, both IRQ
configurations and NORMAL/DEBUG logging, RX-buffer refill races, arbitrary IDs,
overflow, mode/TX guards, RAM concurrency, nanopb encode/decode and actual
MqttPublisher queue freezing. No hardware reception is claimed by host tests.
