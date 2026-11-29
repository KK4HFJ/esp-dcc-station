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

## 5. Programming track ACK (phase 4)
Decoder ACK = at least 60 mA for about 6 ms over the baseline on PROG. **Test mode:** ACK read from a GPIO
line, pulsed by the decoder node, so it works with no booster.

## 6. Protocol (phase 2)
`<s>` (version, power, every `<H>`), `<1>`/`<0>`/`<1 MAIN|PROG|JOIN>`, `<t cab speed dir>`, `<t cab>`,
`<F cab fn 0|1>`, `<!>`, `<T id 0|1>`, `<JT>`, `<JR>`, `<JI>`, `<JG>`, `<W cv value>`, `<R cv>`,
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
4a. Two outputs, each MAIN / DC (PWM, a cab) / off, switched at run time; DRV8874 pins, current sense, trip, NVS. **Written, host-tested**; bench test with LEDs and a pot (the DRV8874s are 1–2 months away). (DC cab control for Steve's layout now, DCC later on the same board.)
4b. PROG: service-mode packets on their own RMT channel, ACK detection (current, or the test-mode GPIO line).
5. Turnouts and accessories, NVS roster; book chapter and an Instructable.
