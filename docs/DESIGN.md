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

**Not in v1:** EXRAIL (automation goes to MQTT/n8n), RailCom, district tracks beyond MAIN + PROG,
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

## 4. Power and current (phase 4)
ADC current sense per track every 1 ms, calibration in NVS. Trip after 10 ms over the limit (MAIN 3 A,
PROG 250 mA default), retry with back-off, `<p0 MAIN>`. Boots with power off.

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
3. MQTT; decoder node. **Written; host-tested (MQTT matches dccex_mqtt_bridge.py; station → decoder chain on paper).** Hardware test pending.
4. Power, current, trip, PROG + ACK.
5. Turnouts and accessories, NVS roster; book chapter and an Instructable.
