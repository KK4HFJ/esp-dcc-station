# esp-dcc-station: design

A new, small DCC command station for ESP-IDF that speaks the DCC-EX native protocol, so the tools
built around DCC-EX keep working. Written for *The Connected Layout* book.

## Why not port DCC-EX
- EX-CommandStation runs on the **classic ESP32-WROOM-32 only**; dcc-ex.com says the S2, S3, C3 etc.
  "are not supported at present" because of how it uses the RMT hardware.
- Taking all of it off Arduino means rewriting the waveform, ACK detection, track manager, WiThrottle,
  HAL drivers and EXRAIL (built on Arduino-style macros).
- DCC-EX is GPL-3.0. **This project is written fresh from the NMRA standards and the DCC-EX protocol
  documentation, with no DCC-EX code, and is MIT-licensed.** Speaking the same protocol isn't copying.

## Goals
- ESP32-S3 and classic ESP32, ESP-IDF 5.3+, C, no Arduino core.
- Drop-in: TCP 2560 and USB serial speak the DCC-EX protocol subset used by the PanelWorks desk panel,
  dccex_mqtt_bridge, JMRI and Engine Driver.
- MQTT built in, same `layout/...` topics as the bridge.
- Testable with no track and no booster.

**Not in v1:** EXRAIL (automation goes to MQTT/n8n), RailCom, more than two track outputs,
WiThrottle, I/O expanders.

## 1. DCC signal (NMRA S-9.1)
- "1" = 58 µs + 58 µs, "0" = 100 µs + 100 µs. Preamble of 1s (16 on MAIN, 22 in service mode), start bit
  0, bytes each followed by 0, XOR byte, end bit 1.
- RMT peripheral, one TX channel per track (S3 has 4 TX channels, classic 8). One DCC bit = one RMT
  symbol at 1 MHz.
- Continuous output with no gaps: one never-ending transmission using the **simple encoder**, whose
  callback pulls bits from `dcc_stream` (phase 1). The loopback self-test measures every half-bit.
- Output goes to an H-bridge's inputs and enable. Nothing needs the bridge for testing.

## 2. Packets (NMRA S-9.2, S-9.2.1, S-9.2.3): `dcc_packet.c`
128-step speed `addr 3F dir|speed`; short and long addresses; functions F0–F28 in five groups; per-loco
and broadcast e-stop; idle `FF 00 FF`; reset `00 00 00`; basic accessory; service mode direct
write/verify byte and bit manipulation.

## 3. Scheduler (phase 2)
Active-loco table (up to 50). MAIN repeats every loco's speed in turn; functions less often and at once
when they change; a new command goes out immediately; idles fill gaps.

## 4. Track outputs: DCC or DC, with current sensing (phase 4; revised 29 Nov)
Steve's layout is DC today (cab control with block toggles), DCC later. So, like DCC-EX's
TrackManager and the EX-CSB1, the station gets **two outputs, A and B, each switchable at run time**:

| Mode | Output | Driven by |
|---|---|---|
| `MAIN` | DCC signal (RMT) through the H-bridge | the scheduler |
| `PROG` | DCC service-mode packets, long preamble | programming commands |
| `DC <cab>` | 20 kHz PWM (LEDC) through the H-bridge: duty from the cab's speed step, polarity from its direction | the same `<t cab speed dir>` / MQTT `loco/<cab>/set` as a loco |
| `NONE` | off | |

- Implementation (4a): `components/dcc_station/tracks.c` (modes, power, DC duty, trip; host-tested) and
  `main/tracks_hw.c` (pins: in MAIN the PH pin gets the RMT signal through the GPIO matrix, the same
  signal as DCC_MAIN_GPIO, so the loopback self-test still works; DC = LEDC PWM on EN). Pins in
  `main/board.h`. Limits, CS scaling (mV/A), start duty and PWM frequency in menuconfig for now.
- Commands follow DCC-EX's TrackManager: `<= A MAIN>`, `<= B DC 2>`, `<= A NONE>`, `<=>` lists them.
  Saved in NVS. Defaults for Steve's layout: `A = DC 1`, `B = DC 2` (cab 1 and cab 2).
- So a DC output is driven exactly like a loco: the PanelWorks desk panel, Engine Driver, MQTT and n8n
  need no changes. E-stop and power off drop the duty to 0 at once.
- Switching an output between DC and DCC turns it off first.
- **Going DCC later:** set every block toggle to one output, `<= A MAIN>`. Same board, same wiring.
- DC details: duty = minimum (start voltage, menuconfig) + speed step scaled to the maximum; PWM
  frequency 20 kHz (quiet); the station's own momentum is off (the throttle does it).

**H-bridge: one Pololu DRV8874 carrier (#4035) per output** (chosen 29 Nov; the same chip as the
EX-MotorShield8874). Not L298N modules: sense pins grounded, lossy, no trip.
- 4.5–37 V, 2.1 A continuous with no heat sink, 3.3 V logic OK. VIN is reverse-protected; use VIN.
- **PH/EN mode** (PMODE tied to GND; latched when the chip wakes). MAIN/PROG: EN high, PH = the RMT
  DCC signal. DC: PH = direction, EN = 20 kHz LEDC PWM. So each output needs the same two GPIOs in
  every mode, plus SLP (shared, driven high once set up; the board holds it low = asleep), FLT
  (open drain, internal pull-up, read as an extra trip) and CS (to an ADC1 pin).
- CS gives about 1.1 V/A, so the ESP32 ADC (12 dB attenuation, ~3.1 V) reads up to about 2.8 A.
- The chip's own limit (VREF pulled to SLP: about 2.9 A with 3.3 V on SLP) stays as the backstop;
  the firmware trip comes first.

**Current and trip:** ADC per output every 1 ms, calibration in NVS (mA per count for the board used).
Overload: trip after 10 ms over the limit (MAIN and DC 2 A, PROG 250 mA by default), retry with
back-off, report `<p0 A>`-style power changes. `<JI>` and MQTT `layout/current/*` give real mA. Boots
with every output off.

**Testing without track:** a 12 V bulb or a small DC motor on a DC output (direction, duty, momentum
from the throttle); a power resistor across an output to check the current reading and the trip; the
loopback self-test for MAIN.

## 5. Programming track (phase 4b)
- **Signal:** a second RMT TX channel (S3 GPIO 12, classic GPIO 21) with its own `dcc_stream`, whose
  packet source is `prog_next()` (`components/dcc_station/prog.c`): 22-bit preambles, idles when nothing
  runs, resets between steps. A PH pin in PROG mode gets it through the GPIO matrix, read from that pin's
  `GPIO_FUNCn_OUT_SEL`, as MAIN does. While JOINed, PROG carries MAIN. RMT memory: S3 TX 2 × 96 (all four
  blocks); classic 128 + 128 TX + 256 loopback RX = 512.
- **Steps (S-9.2.3 direct mode):** verify = reset ×3, verify ×5, reset ×1; write = reset ×3, write ×5,
  reset ×6. After power-on, 20 resets first. Each step ends 20 ms after its last packet is handed over, so
  the packets still in the RMT buffer (up to ~96 bits) are on the track before the ACK window closes.
- **Operations:** `<R cv>` = 8 bit verifies + a byte verify (tried twice); `<W cv v>` = write + verify;
  `<V cv v>` = verify, else read; `<V cv b v>` = verify the bit, else the other value; `<B cv b v>` = write
  bit + verify bit; `<R>` = CV29, then CV17/18 or CV1; `<W addr>` = CV1 + CV29.5 = 0, or CV17, CV18 +
  CV29.5 = 1. Replies follow DCC-EX 5's command summary (`<v cv value>`, the callback form
  `<r n|s|cv value>`, `<w addr>`, `<r addr>`), -1 on failure. A non-blocking state machine: the station
  starts it, `station_poll()` (every 1 ms, from the tracks task) moves it on and sends the answer to the
  client that asked.
- **ACK:** at least 60 mA (menuconfig, `<D ACK LIMIT>`) over the baseline, or the ACK pin high, for 3
  samples (~3 ms) in a row inside the window. The baseline is a ~16 ms average of the PROG output's
  current, updated only outside the windows. **Test mode:** the ACK pin (S3 GPIO 13), pulsed for 6 ms by
  the decoder node, so it works with no H-bridge.
- **Decoder node service mode** (`loco_decoder.c`): a `0111CCAA` packet counts only after a reset or
  another service packet, and acts once, on the second identical copy. CVs 1, 7, 8, 17, 18, 29; writes to
  1/17/18/29 change the active address and are saved in NVS once programming has been quiet for 2 s.

## 6. Protocol (phase 2)
`<s>` (version, power, every `<H>`), `<1>`/`<0>`/`<1 MAIN|PROG|JOIN>`, `<t cab speed dir>`, `<t cab>`,
`<F cab fn 0|1>`, `<!>`, `<T id 0|1>`, `<JT>`, `<JR>`, `<JI>`, `<JG>`, `<W cv value>`, `<R cv>`, `<V ...>`, `<B ...>`,
`<W addr>`; broadcasts `<l>`, `<p>`, `<H>` to every client. Same parser on TCP and USB. Wi-Fi settings in
NVS.

## 7. MQTT (phase 3)
Same topics and payloads as dccex_mqtt_bridge (`layout/power/*`, `layout/turnout/<id>`,
`layout/loco/<cab>` + `/f<n>`, `layout/current/*`, `layout/cs/info`, the `/set` commands), Last Will on
`layout/cs/status`. Turnouts can be DCC accessories or MQTT-only (a servo node). Its own broker login.

## 8. Storage
Roster, turnouts, Wi-Fi, MQTT and calibration in NVS. Flash writes pause the RMT interrupt unless it's
IRAM-safe: phase 2 must either make the encoder path IRAM-safe or only write NVS with track power off.

## Components
`dcc_core` (packets, bit stream, decoder: plain C, host-tested) · `dcc_rmt` (waveform, loopback) ·
`scheduler` · `power` · `protocol` (host-tested) · `net` · `mqtt_link` · `store` · `main`.
Companion firmware **dcc-decoder-node**: a logic-level DCC decoder on a second ESP32 (RMT RX +
`dcc_decode`), LEDs for F0–F4, a ULN2003 + stepper as the "motor", ACK line in service mode.

## Testing with no track
1. Host tests: packets byte for byte, stream/decoder round trip, protocol replies matching `dccex_sim.py`.
2. Loopback on one board: output jumpered to an input, RMT RX, every half-bit checked (±3 µs) and every
   packet decoded back.
3. Two boards, one wire: station → decoder node. Throttle on cab 3 turns the stepper; F0 lights an LED;
   program CV1 with the ACK line.
4. Whole system: desk panel, layout simulator and signal node against the real station.
5. With an H-bridge and track: current sense, trip, real ACK.

## Phases
1. Packets + host tests, RMT waveform + loopback self-test. **Done, tested on an S3.**
2. Scheduler, protocol, TCP 2560, USB serial. **Done, tested on an S3** (desk panel, bridge + layout simulator). Wi-Fi from menuconfig (NVS later); the RMT interrupt path is IRAM-safe.
3. MQTT; decoder node. **Done, tested** (S3 station on MQTT, classic decoder node with MCPWM-captured edges: 0 bad half-bits).
4a. Two outputs, each MAIN / DC (PWM, a cab) / off, switched at run time; DRV8874 pins, current sense, trip, NVS. **Bench-tested 29 Nov** with LEDs and a pot; 37 h with no reset. Real current waits for the DRV8874 (end of January). (DC cab control for Steve's layout now, DCC later on the same board.)
4b. PROG: service-mode packets on their own RMT channel, ACK detection (current, or the test-mode GPIO line), decoder node service mode. **Written, host-tested 1 Dec** (the whole loop on a PC, ACK by pin and by current, with and without RMT buffer lag); bench test next.
5. Turnouts and accessories, NVS roster; book chapter and an Instructable.
   - **5a: host-tested 2 Dec.** Turnouts as DCC-EX: `<T id DCC addr sub>`, `<T id DCC linear>`,
     `<T id SERVO vpin thrown closed [profile]>` (thrown first, as DCC-EX; fixed 4 Dec), `<T id VPIN vpin>`, `<T id>` (delete), `<T id X>`;
     `<a ...>` accessories; `<E>` saves definitions (and the roster) to NVS (`layout` namespace: `turnouts`,
     `states`, `roster` blobs, each a 4-byte header + the structs), `<e>` erases them; states saved 2 s
     after the last change once saved. Our extensions: a trailing quoted description on any definition,
     and `<D ROSTER cab "name" "functions">` / `<D ROSTER cab>` (DCC-EX has no run-time roster command).
     SERVO/VPIN turnouts send no DCC packet: MQTT `turnout/<id>` plus retained `turnout/<id>/servo`
     (`{"vpin","closed","thrown","profile"}`) or `/vpin` from the `<T id X>` reply. Saves run in a
     priority-2 task outside the station mutex and wait while a programming operation is in progress.
     Fixed on the way: accessory 'on' copies go as a burst (they were interleaved with the 'off').
   - **5b: written, host-tested 4 Dec.** `servo_node/` on a classic ESP32: subscribes `turnout/+` and
     `turnout/+/servo`, moves each servo whose vpin is its own at the profile's speed (DCC-EX's times from
     `IO_Servo.h`: fast 0.5 s, medium 1 s, slow 2 s end to end; a partial move takes its share; bounce is
     our own curve). Two backends (menuconfig): straight from GPIOs with LEDC (50 Hz, 12 bits, up to 8)
     or PCA9685 boards (vpin 100–115 = 0x40, 116–131 = 0x41). The first move after a start is instant (the
     arm's position is unknown); pulses stop 0.5 s after a move unless the profile has DCC-EX's 0x80 bit;
     positions clamped to 100–500 by default. Logic in `components/servo_core` (plain C, 38 host checks).
   - **5c: written, host-tested 5 Dec.** `crossing_node/` (classic ESP32) + `components/crossing_core`.
     IR sensors between the rails (Steve's choice over block current sensing, which misses cars that draw
     no current): A and B on the approaches, I at the road; a sensor is clear after 2 s uncovered (gaps
     between cars); the far approach is locked out until the departing train has passed it; 60 s release
     for a train stopped short. US rules (MUTCD Part 8, 49 CFR 234): lamps alternate at 35–65/min
     (45), gate down no sooner than 3 s after the lamps (then 4 s travel), up before the lamps stop
     (6 s), fail-safe down after 30 s without MQTT (Steve). MQTT `crossing/<id>/state`, `/mode`, `/set`
     (AUTO/ON/OFF). Sensors wired or from the simulator (`sim/ir/X1a`, `X1i`, `X1b`, added to the
     demo layout). Design notes: `claude/grade-crossing-design.md` in the Project.
