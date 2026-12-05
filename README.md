# esp-dcc-station

A DCC command station for the **ESP32 and ESP32-S3**, written for **ESP-IDF** (no Arduino). It's
written fresh from the NMRA DCC standards and speaks the
[DCC-EX](https://dcc-ex.com) native `<...>` protocol, so the
[PanelWorks desk panel](https://github.com/KK4HFJ/dccex-panelworks), JMRI and Engine Driver can drive
it. MQTT is built in, using the same `layout/...` topics as
[dccex_mqtt_bridge](https://github.com/KK4HFJ/dccex-panelworks/tree/main/mqtt).

Why: EX-CommandStation runs only on the classic ESP32-WROOM-32 and is built on the Arduino core.
This runs on the S3 too, and is small enough to read. It's part of the *Connected Layout* book.

**Status: phases 1–3 of 5 done and tested on hardware (ESP32-S3 station, classic ESP32 decoder node); phase 4a (track outputs), 4b (programming track), 4c (fake decoder, POM) and 5a (turnouts, accessories, NVS) bench-tested.**
It makes a clean DCC signal, answers the DCC-EX protocol on USB and Wi-Fi (the PanelWorks desk panel,
the MQTT bridge and the layout simulator run against it) and, in phase 3, speaks MQTT itself and
drives a decoder node. No track power control yet.

| Phase | | |
|---|---|---|
| 1 | Packets, the RMT waveform, loopback self-test | **done**: tested on an ESP32-S3, 28 Nov 2026 |
| 2 | Scheduler, DCC-EX protocol on TCP 2560 and USB | **done**: tested on an ESP32-S3, 29 Nov 2026 |
| 3 | MQTT; a second ESP32 as a logic-level decoder (LED + ULN2003 stepper as the "motor") | **done**: tested 29 Nov 2026 (results below) |
| 4a | Two outputs, each DCC or **DC (PWM, a cab)** or off, switched at run time; one Pololu DRV8874 per output, current sense and trip | **bench-tested** 29 Nov 2026 with LEDs and a pot (results below); real current waits for the DRV8874s |
| 4b | Programming track: service mode on its own RMT channel, ACK from current or a test pin; decoder node answers in service mode | **bench-tested** 2 Dec 2026: every step passed (results below); the current ACK waits for the DRV8874 |
| 4c | The fake decoder (NMRA CVs with real effect, momentum, speed curves, consist) and programming on the main (POM) | **bench-tested** 2 Dec 2026: steps 14–17 pass (results below) |
| 5a | Turnouts (DCC, SERVO, VPIN) and accessories as DCC-EX, `<E>`/`<e>` to save them in NVS, the roster in NVS; the fake decoder answers accessory packets | **bench-tested** 3 Dec 2026: steps 18–27 pass (results below) |
| 5b | A servo node for SERVO turnouts, over MQTT: servos straight on ESP32 pins (LEDC) or on PCA9685 boards | **bench-tested** 5 Dec 2026 with an SG90 on GPIO 25: steps 38–47 pass (results below); the PCA9685 path isn't run on hardware yet |
| 5c | The grade crossing: IR sensors between the rails, alternating lamps, bell, servo gate, fail-safe down | **written, host-tested** 5 Dec 2026 (42 checks + the simulator's trains replayed); bench test next |

The design is in [docs/DESIGN.md](docs/DESIGN.md).

## How the signal is made

Each DCC bit is one symbol of the ESP32's RMT peripheral at 1 MHz: a 1 is 58 µs high + 58 µs low, a 0 is
100 + 100 µs (NMRA S-9.1). One transmission is started and never ends: RMT's *simple encoder* asks for
more symbols as its buffer drains, and gets them straight from the packet stream, so there are no
gaps between packets.

## Build and run

Needs **ESP-IDF 5.3 or later**.

```bash
idf.py set-target esp32s3        # or esp32
idf.py menuconfig                # esp-dcc-station -> Wi-Fi name and password (leave empty for USB only)
idf.py build flash monitor
```

The Wi-Fi settings live in `sdkconfig`, which isn't committed.

It talks the [DCC-EX native protocol](https://dcc-ex.com/reference/software/command-summary-consolidated.html)
on the console (UART0) and on **TCP port 2560**, like a DCC-EX station's Wi-Fi. Point the PanelWorks desk
panel at it (`DCCEX_PORT=socket://<its IP>:2560`, or its COM port), or JMRI, or Engine Driver.

| Command | Reply |
|---|---|
| `<s>` | `<iDCC-EX V-5.6.6 / ESP32-S3 / esp-dcc-station G-0.5.1>`, the power state, `<H id state>` per turnout |
| `<1>` `<0>` `<1 MAIN>` `<0 PROG>` `<1 JOIN>` `<1 A>` `<0 B>` | broadcast `<p1 A>` ... `<p1 MAIN>` (MAIN includes DC outputs) |
| `<=>` `<= A MAIN>` `<= B DC 2>` `<= A DCX 3>` `<= B NONE>` | list / set what each output does (below) |
| `<t cab speed dir>` / `<t cab>` | broadcast / reply `<l cab 0 speedByte functions>` |
| `<F cab fn 0\|1>` (F0–F28) | broadcast `<l ...>` |
| `<!>` | emergency stop, every loco |
| `<T id 0\|1\|T\|C>`, `<T>`, `<T id X>` | broadcast `<H id 0\|1>`; list (`<X>` if none); examine: `<H id DCC addr sub state>`, `<H id SERVO vpin thrown closed profile state>`, `<H id VPIN vpin state>` |
| `<T id DCC addr sub>`, `<T id DCC linear>`, `<T id SERVO vpin thrown closed [profile]>`, `<T id VPIN vpin>`, `<T id>` | define / redefine / delete a turnout: `<O>` or `<X>` (below) |
| `<a addr sub 0\|1 [onoff]>`, `<a linear 0\|1>` | a DCC accessory packet; no reply (as DCC-EX) |
| `<E>`, `<e>` | save turnouts and roster to NVS: `<e turnouts 0 0>`; erase the saved turnouts: `<O>` |
| `<D ROSTER cab "name" "F0/F1/*F2/...">`, `<D ROSTER cab>` | add or replace a roster entry; delete one (`<O>`/`<X>`); saved by `<E>` |
| `<JT>` `<JT id>` `<JR>` `<JR id>` `<JG>` `<JI>` `<#>` `<c>` | as DCC-EX |
| `<D LOOPBACK>` | self-test (below) |
| `<D STATS>` | packets sent: commands, refresh, idle; each RMT channel's encoder interrupt (calls, longest call, longest gap between calls); the last crash, if there was one |
| `<D TRACKS>` | each output: mode, power, what it's driving, duty, mA, fault |
| `<R>` `<R cv>` `<W addr>` `<W cv value>` `<V cv value>` `<V cv bit value>` `<B cv bit value>` | programming track (below) |
| `<w cab cv value>`, `<b cab cv bit value>` | programming on the main (POM): four copies back to back, no reply (as DCC-EX) |
| `<D PROG>`, `<D ACK LIMIT mA>` | programming track: ACK baseline, the last operation's longest ACK and peak; set the ACK threshold |

Every change is broadcast to every client, so two panels follow each other. As on a DCC-EX station,
`<s>` also re-broadcasts the power state to everyone.

Why `DCC-EX V-5.6.6` in the `<i>` line: clients recognise a DCC-EX station by that prefix and choose
protocol features by the version. This station speaks that protocol; the rest of the line says what it
really is.

The turnouts and roster start as the [demo layout](https://github.com/KK4HFJ/dccex-panelworks/tree/main/mqtt/layout_sim)'s
(turnouts 1–5, cabs 3 and 1225) until you save your own.

### Turnouts, accessories and the roster (phase 5)

Turnouts are defined with DCC-EX's `<T ...>` commands, so JMRI's turnout table works unchanged:

| Kind | Define | What happens on `<T id 1>` |
|---|---|---|
| DCC | `<T 6 DCC 26 1>` or `<T 6 DCC 102>` (linear: address (n−1)/4+1, sub (n−1)%4, as DCC-EX and JMRI) | accessory packets: coil on three times back to back, then off |
| SERVO | `<T 10 SERVO 100 205 410 2>`: vpin, **thrown** then **closed** position (DCC-EX's order; counts of 4.88 µs, 0–4095: 205 = 1.0 ms, 410 = 2.0 ms), profile 0 instant, 1 fast (0.5 s), 2 medium (1 s), 3 slow (2 s), 4 bounce (default 1) | no DCC packet: MQTT `turnout/10` = `T`; the [servo node](servo_node) moves it |
| VPIN | `<T 11 VPIN 120>` | no DCC packet: MQTT `turnout/11` = `T`, for a node's output pin |

- One extension to DCC-EX: a quoted description at the end of any definition, `<T 6 DCC 26 1 "Yard track 3">`,
  shown by `<JT 6>` and published on `turnout/6/name`. Redefining a turnout keeps its state, and its
  description unless a new one is given. `<T id>` deletes it (and clears its MQTT topics).
- **Correction (4 Dec 2026):** before station 0.5.1 the SERVO form took the *closed* position first.
  DCC-EX takes **thrown first** (`DCCEXParser.cpp` `parseT`, `ServoTurnout::create`), in the definition and
  in the `<T id X>` reply alike; the station now does too. A turnout defined before the fix and saved with
  `<E>` keeps its stored positions as they were meant at the time; redefine it to swap them.
- **Saving works as in DCC-EX:** definitions are kept only after **`<E>`** (here it saves the roster
  too). Once saved, thrown/closed states are saved 2 s after the last change, and come back at boot.
  **`<e>`** erases what's saved (the turnouts in use stay until a restart). With nothing saved, the
  demo turnouts and roster are used (the boot log says which). After every MQTT (re)connect the
  station also clears the retained topics of any turnout the broker still has but the station
  doesn't (deleted while MQTT was down, or erased with `<e>` before a restart): it subscribes to
  `turnout/+` for 3 s, notes the ids, and clears the strangers. Saves run in a low-priority task, never during a programming-track
  operation.
- `<a ...>` sends an accessory packet without a turnout: `<a 25 2 1>` (address, sub, output), `<a 99 1>`
  (linear), `<a 25 2 1 1>` (only the 'on' packet; `0`: only 'off').
- DCC-EX has no command to edit the roster at run time (it comes from EXRAIL), so this station adds
  **`<D ROSTER cab "name" "functions">`** (name up to 31 characters, functions up to 119, `*` for
  momentary, as DCC-EX) and `<D ROSTER cab>` to delete. Up to 16 locos and 32 turnouts.

### Track outputs (phase 4)

Two outputs, **A** and **B**, each a [Pololu DRV8874 carrier](https://www.pololu.com/product/4035), and
each switchable at run time, as in DCC-EX's TrackManager:

| Mode | The output carries | Powered by |
|---|---|---|
| `MAIN` | the DCC signal | `<1>`, `<1 MAIN>`, `<1 A>` |
| `DC cab` / `DCX cab` | PWM (20 kHz): duty from that cab's speed step, polarity from its direction (`DCX`: reversed) | the same; drive it with `<t cab speed dir>` or MQTT `loco/<cab>/set`, like a loco |
| `PROG` | the programming track: service-mode packets (below). While JOINed it carries MAIN instead | `<1 PROG>`, `<1 JOIN>`; and by itself for each programming command |
| `NONE` | nothing | |

The defaults suit DC cab control with block toggles: **A = `DC 1`, B = `DC 2`** (menuconfig → Track
outputs). `<= A MAIN>` and every block on output A turns the layout into DCC with no rewiring. Modes are
kept in NVS; every output starts **off** at boot. Changing an output's mode switches it off first.

Each output's current is read every 1 ms (`<JI>` and MQTT `layout/current/*` give mA). Over the limit
(2 A for MAIN/DC, 250 mA for PROG, menuconfig) for 10 ms, or with the driver's FLT pin low, the output is
switched off and retried after 1, 2, 4, 8, then every 16 s (`<* Output A overload ... *>`); 10 s without
a trip resets the back-off. `<JI>` shows `-1` (MQTT `SHORT`) while it's off.

Wiring (per output; the classic ESP32's pins are in `main/board.h`):

| DRV8874 | ESP32-S3, output A | output B |
|---|---|---|
| PH | GPIO 4 | GPIO 7 |
| EN | GPIO 5 | GPIO 15 |
| CS | GPIO 1 | GPIO 2 |
| FLT | GPIO 6 | GPIO 16 |
| SLP (both) | GPIO 17 | |
| PMODE | **GND** (PH/EN mode) | |
| GND | GND | |
| VIN | track supply (12–15 V) | |
| OUT1, OUT2 | the two rails of that output | |

**Bench test without the drivers:** an LED (with a resistor) on EN shows the PWM getting brighter with
the throttle, an LED on PH shows the direction (or flickers with DCC), a 10 k pot between 3.3 V and GND
with its wiper on CS stands in for the current (about 2.2 V = 2 A trips it), and a jumper from FLT to
GND fakes a driver fault. In MAIN mode the decoder node can listen on PH instead of GPIO 10.
**Bench wiring for the current-sense pins, until the DRV8874s arrive:**

| Pin | Connect | Why |
|---|---|---|
| CS A (S3 GPIO 1) | the 10 k pot's wiper (pot ends to 3.3 V and GND), turned to its GND stop so `<JI>` answers `<jI 0 …>` | stands in for output A's current; turn it up only to test the trip (about 2.2 V = 2 A). The S3's ADC reads nothing for the first ~1/8 turn, then jumps to 85–240 mA |
| CS B (S3 GPIO 2) | GND (a wire or 10 kΩ) | no driver on output B: the reading must be a steady 0. Tested 3 Dec: baseline 0 mA, peak +0 mA, and every programming-track read correct with `<D ACK LIMIT 60>` |

When a DRV8874 arrives, its CS output replaces the pot (or the GND wire) on that pin.

**Never leave a CS pin floating.** On an output with no driver and no pot, tie CS to GND (a 10 kΩ
resistor or a wire). A floating ADC pin picks up hum: on 3 Dec 2026 output B's open CS read a 105–122 mA
"baseline" with +94 to +102 mA swings lasting milliseconds, long enough to pass as programming-track
ACKs, so CV reads came back wrong (writes and the ACK-pin-only mode, `<D ACK LIMIT 0>`, were fine).

### Programming track (phase 4b)

An output set to `PROG` (`<= B PROG>`) carries the service-mode signal, which has its own RMT channel
(S3 GPIO 12, classic GPIO 21) and its own packet source, routed to that output's PH pin like MAIN. Each
command switches the output on by itself (20 reset packets first, for the decoder to wake), and off
again afterwards if it was off. Written from NMRA S-9.2.3, direct mode:

| Command | Does | Reply (as DCC-EX 5) |
|---|---|---|
| `<R cv>` | 8 bit verifies, then a byte verify to confirm (tried twice) | `<v cv value>` |
| `<R cv n s>` | the same (JMRI's callback form) | `<r n\|s\|cv value>` |
| `<W cv value>` / `<W cv value n s>` | write, then verify (tried twice) | `<r cv value>` / `<r n\|s\|cv value>` |
| `<V cv value>` | verify the guess; if wrong, read it | `<v cv value>` |
| `<V cv bit value>` | verify the bit; if wrong, the other value | `<v cv bit value>` |
| `<B cv bit value>` | write a bit, then verify it | `<r 0\|0\|cv bit value>` |
| `<R>` | CV29; then CV17 + CV18 (long) or CV1 (short) | `<r addr>` |
| `<W addr>` | 1–127: CV1, CV29 bit 5 clear; 128–10239: CV17, CV18, CV29 bit 5 set | `<w addr>` |

`-1` in place of the value when it fails: no ACK, no PROG output, JOINed, an overload, or the output
switched off part way. A second programming command while one runs gets `<X>`. A read takes about 1 s,
`<R>` 2–3 s.

Each step is reset ×3, the packet ×5, then reset ×1 (verify) or ×6 (write, for the decoder to recover),
then 20 ms more of resets so the last packets have really left the RMT buffer. An **ACK** counts when,
during the packets and the resets after them, the PROG output's current is at least 60 mA over its
baseline (a slow average taken outside those windows; `<D ACK LIMIT mA>`, menuconfig) **or** the ACK pin
(S3 GPIO 13, classic GPIO 22) is high, for at least 3 ms in a row. A decoder answers with 6 ms.

**Bench test without an H-bridge:** the decoder node answers in service mode and pulses an ACK line
(its GPIO 18) for 6 ms. Wire the node's DCC input to output B's PH pin (GPIO 7) and its GPIO 18 to the
station's GPIO 13, `<= B PROG>`, `<D ACK LIMIT 0>` (the pin only, since nothing real is on CS), then
`<R 1>` → `<v 1 3>`.

### MQTT (phase 3)

Set a broker in `idf.py menuconfig` → esp-dcc-station (`mqtt://host:1883`, or `mqtts://host:8883` with the
broker's CA certificate in `main/mqtt_ca.pem`, which isn't committed), plus a login and the topic prefix
(`layout`). The station then publishes the same topics as
[dccex_mqtt_bridge.py](https://github.com/KK4HFJ/dccex-panelworks/tree/main/mqtt) and takes the same
`/set` commands, so ESP32 nodes, panels and n8n follow it with no PC in between:

| Topic | Payload |
|---|---|
| `layout/bridge/status` (retained, Last Will) | `online` / `offline` (the bridge's topic, so existing nodes work; change it in menuconfig) |
| `layout/cs/info` | `DCC-EX V-5.6.6 / ESP32-S3 / esp-dcc-station G-0.4.2` |
| `layout/power/main`, `prog`, `join` | `ON` / `OFF` |
| `layout/turnout/<id>`, `.../name` | `C` / `T`, the description |
| `layout/turnout/<id>/servo` | SERVO turnouts: `{"vpin":100,"closed":205,"thrown":410,"profile":2}`, for a servo node (phase 5) |
| `layout/turnout/<id>/vpin` | VPIN turnouts: the vpin (phase 5). A deleted turnout's topics are cleared |
| `layout/loco/<cab>` | `{"speed": 40, "dir": "F", "estop": false, "functions": 1}` |
| `layout/loco/<cab>/f<n>` | `0` / `1` |
| `layout/current/main`, `prog` | mA every 2 s (0 until phase 4), not retained |
| `layout/cs/diag` | `<* ... *>` lines, not retained |
| commands | `layout/power/set` ON/OFF/JOIN, `layout/turnout/<id>/set` T/C, `layout/loco/<cab>/set` `{"speed":40,"dir":"F"}`/STOP/ESTOP, `layout/loco/<cab>/f<n>/set` 1/0, `layout/estop/set` |

Don't run the Python bridge against the station at the same time: they'd share the status topic.
The mapping (`components/layout_mqtt`) is plain C; `test/host/compare_with_bridge.py` feeds it and the
Python bridge the same 45 station messages and MQTT commands and checks they publish and command the
same. On purpose, after every reconnect it re-sends each loco's `f<n>` topics too.

`sdkconfig.defaults` sets `CONFIG_MQTT_POLL_READ_TIMEOUT_MS=20`. With esp-mqtt's default (1000 ms)
it sends only about one queued message a second, so changes showed up 23–29 s late and some were
dropped when the outbox expired them. If you built before this change, delete `sdkconfig` (or set it in
menuconfig → ESP-MQTT) so the new defaults apply. They also switch to 4 MB flash with a 1.5 MB app
partition, since the app is already ~0.9 MB.

Every 60 s the console also gets `stack free: mqtt_current N, mqtt_task N, …`: each task's lowest free
stack since boot, in bytes. It was added after `mqtt_current` (then 3 KB, now 6 KB) overflowed on
board B on 2 Dec, 35 min into a run: its path runs `station_command` → `layout_mqtt` → esp-mqtt, and an
occasional log line from esp-mqtt on that path (newlib's `vfprintf` alone takes ~1.5 KB) pushed it over.
Measured on `ec2a702` (2 Dec, first minute): `mqtt_current` used 3408 bytes, so even an ordinary pass
was over the old 3 KB. The same line showed the event-loop task (`sys_evt`, IDF default 2304) with 404
bytes free; `sdkconfig.defaults` now sets 3584 (an existing `sdkconfig` keeps the old value: change
it in menuconfig → ESP System Settings → Event loop task stack size).

Every 30 s the station puts its Wi-Fi signal on `layout/cs/diag` (`Wi-Fi RSSI -61 dBm, channel 6`), to
tell a weak link from a slow broker. For weak links (the bench boards see −70 to −89 dBm) the station
turns Wi-Fi power save off and gives MQTT connections 20 s (TLS handshakes at −84 dBm took over 10 s).

**Several access points on one SSID?** Set menuconfig → esp-dcc-station → *Weakest access point to
join* to about −75 dBm (default −127, no limit). The station scans every channel and joins the
strongest AP; with the limit, it also refuses a far, weak one and keeps retrying. Leave it off with a
single router, or a station whose only AP is weaker than the limit will never connect.
*Tested 2–3 Dec 2026, 14 h each, on a building network whose near AP moves between channels 1 and 11
every 30–60 min:* without the limit, board B sometimes landed on a far AP (−74 to −91 dBm) and lost
MQTT for minutes at a time; with −75, it never joined a far AP: 21 drops, the longest outage 14 s,
200 s in total, no reboots (heap minimum 163,804 bytes, flat). A sketch on the same network, without
the limit, had six ~5-minute outages after channel changes.

**Phase 3 on hardware (29 Nov 2026):**

| Step | Result |
|---|---|
| Build | station and decoder node build clean (after a Kconfig fix, now in) |
| MQTT over TLS by IP | works without skipping the host-name check |
| 2. Topics on connect | PASS: status, info, power, turnouts and names, locos, current |
| 3. MQTT commands | PASS with the poll-timeout fix: every change on MQTT in 50–180 ms, full sync 0.3 s; the desk panel (TCP) and MQTT follow each other both ways |
| 4. Power cut → Last Will | PASS: `offline` after 45.3 s (keepalive 30 s × 1.5) |
| 5. Simulator + signal node against the station | PASS with no Python bridge: signal aspects within ~250 ms; speed trap 3.650 s = 32.5 mph, same as phase 2 |
| 6–7. Decoder node, cab 3 | PASS: stepper rate 254 at speed 40, 800 at 126; reverse, F0 LED, e-stop at once |
| 8. Wrong address, signal lost | PASS: cab 1225 ignored; wire pulled → stops after 1500 ms |
| 9. Decoder error counts | GPIO-interrupt timing gave ~0.4 % bad half-bits (latency, worse with the motor running). With edges timed by the MCPWM capture hardware: **0 bad half-bits** over ~8,200 packets with the motor turning, 0 checksum errors |
| Signal on station loss | PASS: Last Will → signal UNKNOWN (flashing red) in 0.1 s; back to the right aspect on reconnect. The station now publishes `online` after its state sync: re-checked, the signal goes UNKNOWN → RED with no clear aspect in between |

**Phase 4a on the bench (29 Nov 2026, S3, no DRV8874 yet):** LEDs on EN A (GPIO 5) and PH A (GPIO 4), a
pot on CS A (GPIO 1), a lead on FLT A (GPIO 6).

| Step | Result |
|---|---|
| Build, boot | PASS: clean build; `<= A DC 1>`, `<= B DC 2>`, all off at boot; loopback still PASS |
| DC from a cab | PASS: speed 20 / 60 / 126 → duty 27 / 55 / 100 % (15 % start duty, then linear), reverse flips PH, e-stop drops EN at once; the same from the console, MQTT and the desk panel |
| Current, trip | PASS: pot at 0.58 V → `<jI 526>`; past 2 A → `overload: 2028 mA; off, retry in 1 s`, `<jI -1>` / MQTT `SHORT`, back-off 1, 2, 4, 8, 16 s, holds once the current is back down |
| Driver fault | PASS: FLT to GND trips it the same way; `<0 A>` clears it |
| MAIN on output A | PASS: `<= A MAIN>`, `<1 A>`; the decoder node listening on PH A (GPIO 4) drove the stepper with 0 checksum errors |
| NVS | PASS: the mode survives a power cycle; outputs stay off until `<1>` |
| 30-min soak, console on UART | no reset, no panic; heap steady at ~195 K. One 14 s Wi-Fi drop when the nearest access point changed channel (reason 8), recovered by itself |

### Decoder node (phase 3)

[`decoder_node/`](decoder_node) is a second firmware, for a classic ESP32: it listens to the station's
signal on one wire and acts as the loco decoder for address 3, with a ULN2003 + 28BYJ-48 stepper as the
motor and LEDs for F0 and F1. See [decoder_node/README.md](decoder_node/README.md).

### Grade crossing node (phase 5c)

[`crossing_node/`](crossing_node) is a fourth firmware, for a classic ESP32: one crossing, worked by IR
sensors between the rails (or the layout simulator's), with alternating red lamps, a bell and a servo gate,
timed to the US rules (MUTCD Part 8): lamps 35–65 flashes a minute, gate down no sooner than 3 s after
them, up before they stop, down if MQTT is lost for 30 s. Its logic is plain C in `components/crossing_core`.
See [crossing_node/README.md](crossing_node/README.md), including what warning time a small layout can give.

### Servo node (phase 5b)

[`servo_node/`](servo_node) is a third firmware, for a classic ESP32: it subscribes to the station's
retained `turnout/+` and `turnout/+/servo` topics and moves the servos whose vpins are its own, at the
turnout's profile speed. Servos go straight on ESP32 pins (LEDC, 50 Hz, 12 bits: the same 4.88 µs count as
a PCA9685) or on one or two PCA9685 boards (vpins 100–115, 116–131, as DCC-EX). Its logic is plain C in
`components/servo_core`, tested on a PC. See [servo_node/README.md](servo_node/README.md).

### Self-test

Put a jumper from the DCC output to the loopback input:

| Chip | DCC out | Loopback in |
|---|---|---|
| ESP32-S3 | GPIO 10 | GPIO 11 |
| Classic ESP32 | GPIO 18 | GPIO 19 |

At boot, and whenever you send `<D LOOPBACK>`, it reads 3 s of its own signal back, decodes it and
checks every half-bit:

```
<* LOOPBACK PASS: 392 packets, '1' 58..58 us, '0' 100..100 us, bad 0, checksum 0, framing 0 *>
```

PASS needs every half-bit within ±3 µs and no errors. No booster or track is involved: the output is
3.3 V logic.

**Crash evidence (1 Dec 2026).** Board B had one `Interrupt wdt timeout on CPU0` after 46 h, with
both cores idle in the backtrace and every task in a normal wait in the core dump, so it doesn't
show what held CPU0's tick off. For next time: after any crash reset the station logs the core
dump's summary (task, PC, cause, the first 8 backtrace addresses) and publishes it once on MQTT
`cs/diag`; the 60 s `alive:` line ends with the RMT encoder interrupt's longest call and longest gap
between calls in that minute (MAIN/PROG, µs). A normal gap is half the RMT buffer, about 5–10 ms;
a much longer one means the interrupt itself was held off.

The encoder, the scheduler and the decoder run from the RMT interrupt and are kept in RAM
(`CONFIG_RMT_ISR_IRAM_SAFE` and the components' `linker.lf`), so a flash write (Wi-Fi calibration, NVS)
can't pause the signal.

### What's been tested

- **Phase 1, 28 Nov 2026**, ESP32-S3 DevKitC-1, ESP-IDF 5.4.2: builds with no warnings; three self-tests
  in a row passed, each about 392 packets from 3 s of continuous signal, every half-bit exactly 58 or
  100 µs, no errors. A gap between packets would have shown as a bad half-bit or framing error, so the
  output runs with no gaps.
- **Phase 2, 29 Nov 2026**, same board, ESP-IDF 5.4.2, all seven tests pass:
  - builds with no warnings;
  - USB console: `<s>`, `<t>`, `<F>`, `<T>`, `<D STATS>` answer as expected;
  - self-test with cabs 3 and 1225 moving: about 370 packets, every half-bit exactly 58/100 µs, no errors;
  - self-test right after Wi-Fi connects, over three boots: all PASS, so the RAM-only signal path holds
    while Wi-Fi writes to flash;
  - the PanelWorks desk panel over Wi-Fi: power, throttle, F0, turnouts; a second client follows every
    change, and changes from it show on the panel;
  - the whole system: dccex_mqtt_bridge → MQTT broker (TLS) + the layout simulator, cab 1225 at step 63:
    the speed trap read 3.650 s on four laps in a row, 32.5 scale mph, exactly what the cab was set to.
  - The first build boot-looped: a `const` payload sat in flash, which `CONFIG_RMT_ISR_IRAM_SAFE` refuses.
    Fixed (it's in RAM now, with a comment saying why).

- **Phase 4b, 2 Dec 2026** (build `2c91222`; S3 station, relay1 as the decoder node; relay1's DCC-in on
  PH B = GPIO 7, its GPIO 18 to the station's GPIO 13 as the ACK line). Over the console and TCP 2560,
  every step passed:
  - boot: RMT on GPIO 10 (TX 0) and 12 (TX 1), matrix signals MAIN 81 / PROG 83, loopback PASS
    (490 packets, 0 bad);
  - `<R 1>` → `<v 1 3>` (longest ACK 6 ms); `<R 8>` → `<v 8 13>`, `<R 7>` → `<v 7 1>`;
  - `<W 1 5>` → `<r 1 5>`, `<R>` → `<r 5>`; JOINed, `<t 5 40 1>` drives it;
  - `<W 1225>` → `<w 1225>`; after a reset relay1 comes back on 1225 from NVS and `<t 1225 40 1>`
    drives it; `<W 3>` → `<w 3>`;
  - the JMRI forms: `<R 8 1 2>` → `<r 1|2|8 13>`, `<V 8 10>` → `<v 8 13>`, `<V 29 5 1>` → `<v 29 5 0>`,
    `<B 29 2 1>` → `<r 0|0|29 2 1>`;
  - failures: ACK wire off → `<v 1 -1>`; JOINed → `<v 1 -1>`; a second `<R 1>` while one runs → `<X>`;
  - no false ACK with `<D ACK LIMIT 60>` and nothing on CS: `<R 50>` → `<v 50 -1>`, peak +43 mA. (The
    "baseline" with no H-bridge reads 84–111 mA of ADC noise. Check again with the DRV8874.)
  - 30 of 30 `<R 1>` correct while cab 3 ran at speed 40 on MAIN; over TCP, only the asking client got
    the replies; `<D LOOPBACK>` still PASS;
  - no `last reset:` line after a normal reset; the RMT interrupt's longest call 51 µs (MAIN) / 35 µs
    (PROG), longest gap 7.6–7.9 ms while programming (`<D STATS>` since boot: 91 µs / 7.7 ms MAIN).
- **Phase 4c, 2 Dec 2026** (build `e1bcdf8` on board B and relay1): the fake decoder and POM.
  - relay1's first boot on the new build read the old 4-byte CV save: address 3, CV29 6.
  - `<R 3>` → `<v 3 0>`, `<W 3 20>` → `<r 3 20>`; JOINed, `<t 3 126 1>` reached full output in about
    18.3 s (CV3 20 → 17.9 s, plus the stepper's ~0.5 s inertia); `<t 3 0 1>` stopped it at once (CV4 0).
  - `<w 3 4 10>` (POM) → `POM: CV4 now 10`; full to stop then took about 9.7 s (9.0 s + inertia; timed
    from 10 s stats lines).
  - `<b 3 29 0 1>` → `POM: CV29 now 7`; `<t 3 60 1>` ran the stepper backward (output −117, −470).
  - After a reset the CVs came back from NVS (CV3 20, CV4 10, CV29 7). `<W 8 8>` → `<r 8 -1>` (it reset,
    so CV8 reads 13 and the verify fails, as on a real decoder); then `<R 3>` → `<v 3 0>`, `<R>` → `<r 3>`,
    `<R 29>` → `<v 29 6>`.
  - relay1 logged 1 checksum error and bad half-bits 4 → 13 during the run. The 10 s stats windows showed
    two causes: CV saves to NVS (+1 to +5 per save, and the checksum error during a save while running),
    and the DCC signal starting or stopping (PROG power on/off, `<0>`), which cuts a half-bit at the edge.
  - **Fix `194c6a6`, retested 2 Dec 07:06Z:** `CONFIG_MCPWM_ISR_IRAM_SAFE=y` keeps the capture interrupt
    running during flash writes. Five POM writes while JOINed, each save in its own window: **0 bad
    half-bits, 0 checksum errors**. Stopping the signal (`<0>`) still adds 1, which is expected and harmless:
    the last half-bit is cut short when the track goes dead.

**Wiring two boards together (3 Dec 2026):** with the decoder node wired straight to the station's pins,
board B crashed while idle (4 times, 6–9 min after boot). Each time the chip's timer stopped counting,
followed by an interrupt-watchdog reset and garbled serial. A **1 kΩ resistor in series in each signal wire**
fixed it: clean for 93 min, against 84 min clean with the node unplugged. The 1 Dec 46-hour crash had the
same signature with the node wired to PH A, so it's likely the same cause. The node's README has the
wiring.

**Phase 5a on hardware (3 Dec 2026, `e380ddc`)**, board B + relay1 as the fake decoder, MQTT watched with
`mosquitto_sub`:

| Step | Result |
|---|---|
| 18 Boot, nothing saved | `store: nothing saved: the demo turnouts and roster`; `<s>` → `G-0.5.0`, `<H 1 0>`…`<H 5 0>` |
| 19 DCC turnout | `<T 7 DCC 99 "Test turnout">` → `<O>`; `<JT 7>`, `<T 7 X>` → `<H 7 DCC 25 2 0>`. Throw: `<H 7 1>`, relay1 `accessory 25/2 (linear 99): output 1 on` then `off`; close: output 0 |
| 20 `<a 26 1 1>` | no reply; relay1 `accessory 26/1 (linear 102): output 1 on` / `off` |
| 21 Servo turnout | `<H 10 SERVO 100 410 205 2 0>`; MQTT `turnout/10` C, `/name` Crossover, `/servo` JSON; throw → `turnout/10` T, **no DCC packet** |
| 22 Delete | `<O>`, then `<X>`; turnout 6's four retained topics cleared |
| 23 Roster | `<D ROSTER 4014 …>` → `<O>`; `<jR 3 1225 4014>`; `<JR 4014>` gives name and functions |
| 24 `<E>` | `<e 7 0 0>`; `store: saved turnouts states roster (6 ms)`; RMT encoder longest call 60 µs, gap 7.0 ms (normal) |
| 25 State save | throw, then `store: states (12 ms)` 2.07 s later |
| 26 Reset | `7 turnouts from NVS`, `3 roster entries from NVS`; states and `turnout/10/servo` back |
| 27 `<e>` + reset | `store: erased turnouts (17 ms)`; demo turnouts back; the roster (4014) kept |

relay1: 18,621 packets, 0 checksum errors, 1 bad half-bit (when board B was reset: the known one on
stop). Found and fixed after the run: turnouts 7 and 10 stayed retained on the broker after step 27
(now cleared on reconnect, above), the console task had only 712 bytes of stack left after `<D ROSTER>`
and `<E>` (now 6 KB), and the boot log didn't say the demo turnouts were in use (now it does).

**Phase 5b on hardware (5 Dec 2026, `80f5639`, then `f49b67b`)**: board B (station 0.5.1) on the lab AP;
servo-node-1 on a second classic ESP32 (ESP32-D0WDQ6, CP210x), an SG90 on GPIO 25 through 1 kΩ, powered
from the DevKit's 5V pin with a capacitor across it; `mosquitto_sub` on `layout/#`:

| Step | Result |
|---|---|
| 38 Boot | `vpin 100: GPIO 25`; Wi-Fi ch 1; MQTT at 9.6 s; `layout/node/servo-node-1/status` = `online` |
| 39 Define | `<T 10 SERVO 100 205 410 2 "Servo test">` → `<O>`; `<T 10 X>` → `<H 10 SERVO 100 205 410 2 0>`; node `410 -> 410 (profile 2, 0 ms)`: the first move jumps, then the servo goes limp |
| 40 Medium | throw 410 → 205 and back, ~1.0 s each, smooth (about 1/4 turn); the node moves ~30 ms after board B's reply |
| 41 Profiles | fast 0.48–0.51 s, slow 1.96–1.97 s, bounce 0.80–0.82 s (visible rebounds), instant |
| 42 Reversal | `<T 10 C>` 0.57 s into a throw: `300 -> 410 (profile 2, 536 ms)`, back from the middle with no snap |
| 43 Node reset (thrown) | broker shows `offline` (Last Will) then `online`; MQTT at 9.7 s; `205 -> 205`, no visible move |
| 44 Delete | `<T 10>` → `turnout 10 deleted: output 0 off`; the four topics cleared |
| 45 Another node's vpin | `<T 11 SERVO 116 …>` → `vpin 116 isn't on this node (100-100)`; `<T 11 T>` doesn't move the servo |
| 46 Brownout | none on either board with the SG90 on the 5V pin |
| 47 Idle 15 min | no reset; heap 170 KB, flat |

Found on the bench: the servo task's lowest free stack was 1696 of 4096 bytes. The deepest path is a log
line (`ESP_LOGI`'s vfprintf plus `esp_mqtt_client_enqueue`), not the motion math: it hit that low point
within a minute of a restart that only logged, with no moves. `f49b67b` raised it to 6 KB: 3744 free
after bounce, medium and fast moves. Also, the IDF 5.4 build needed `esp_driver_gpio` in the node's
`PRIV_REQUIRES` (`80f5639`). As on the station, the first MQTT connect can fire before Wi-Fi is up and
logs `Host is unreachable` once; it retries 5 s later.

Notes:
- **The console is on UART0**, the S3 DevKit's "UART" USB socket: logs, panics and the DCC-EX protocol.
  Logs are copied to the native USB socket too (output only). With the console only on native USB, a
  crash message was lost when no host was reading it and the chip reset silently.
- After flashing over the S3's native USB port the board may sit in the bootloader: press RESET, or
  flash and monitor through the UART socket.
- Flash: 4 MB setting, with a 1.5 MB app and a **core dump** partition (`partitions.csv`). After an
  unexplained reboot, `idf.py coredump-info` prints what crashed and where. A task starving a core for
  5 s panics (with a backtrace) instead of only warning.
- Every 60 s the console logs `alive: up … s, heap …, Wi-Fi … dBm ch … AP <BSSID>, A on/off, B on/off`,
  so a log shows whether the station was running through a network outage. Wi-Fi scans every channel
  and joins the strongest access point (useful with mesh or several APs on one SSID), and a drop logs its
  reason code and RSSI.
- The classic ESP32 build is written but not tested on hardware yet.

## Host tests

Everything that isn't hardware (`components/dcc_core`, `components/dcc_station`) is plain C, tested on a PC:

```bash
cd test/host
I="-I../../components/dcc_core/include -I../../components/dcc_station/include"
cc -std=c11 -Wall -Wextra $I ../../components/dcc_core/*.c test_dcc_core.c -o test_dcc_core && ./test_dcc_core
cc -std=c11 -Wall -Wextra $I ../../components/dcc_core/*.c ../../components/dcc_station/*.c test_station.c -o test_station && ./test_station
cc -std=c11 -Wall -Wextra $I ../../components/dcc_core/*.c ../../components/dcc_station/*.c test_tracks.c -o test_tracks && ./test_tracks
cc -std=c11 -Wall -Wextra $I ../../components/dcc_core/*.c test_loco_decoder.c -o test_loco_decoder && ./test_loco_decoder
cc -std=c11 -Wall -Wextra $I ../../components/dcc_core/*.c ../../components/dcc_station/*.c test_prog.c -o test_prog && ./test_prog
cc -std=c11 -Wall -Wextra $I ../../components/dcc_core/*.c ../../components/dcc_station/*.c test_turnouts.c -o test_turnouts && ./test_turnouts
cc -std=c11 -Wall -Wextra $I -I../../components/layout_mqtt/include ../../components/dcc_core/*.c ../../components/dcc_station/*.c ../../components/layout_mqtt/layout_mqtt.c test_layout_mqtt.c -o test_layout_mqtt && ./test_layout_mqtt
cc -std=c11 -Wall -Wextra -I../../components/servo_core/include ../../components/servo_core/servo_core.c test_servo_core.c -o test_servo_core && ./test_servo_core
cc -std=c11 -Wall -Wextra -I../../components/crossing_core/include ../../components/crossing_core/crossing_core.c test_crossing_core.c -o test_crossing_core && ./test_crossing_core
cc -std=c11 -Wall -Wextra -I../../components/crossing_core/include ../../components/crossing_core/crossing_core.c cx_replay.c -o cx_replay
python3 crossing_with_sim.py path/to/dccex-panelworks/mqtt/layout_sim ./cx_replay
cc -std=c11 -Wall -Wextra $I ../../components/dcc_core/*.c ../../components/dcc_station/*.c station_cli.c -o station_cli
python3 compare_with_sim.py path/to/dccex-panelworks/dccex_sim.py ./station_cli
cc -std=c11 -Wall -Wextra -I../../components/layout_mqtt/include ../../components/layout_mqtt/layout_mqtt.c lm_cli.c -o lm_cli
python3 compare_with_bridge.py path/to/dccex-panelworks/mqtt/dccex_mqtt_bridge.py ./lm_cli
```

- `test_dcc_core`: every kind of packet byte for byte, the exact bit sequence, a stream → decoder round
  trip, joining mid-stream, ±4 µs jitter, a flipped bit, a stretched half-bit, the long service-mode
  preamble.
- `test_station`: idles when there's nothing to do; new commands first, twice; refresh alternating speed
  and functions; two locos sharing it; used function groups kept in the refresh; e-stop first; forget;
  turnout packets (coil on ×3, off ×1); power callback; defining a turnout; the whole chain from a
  command to decoded packets; and the phase 3 bench on paper: station → signal with ±4 µs jitter →
  decoder node at address 3 (speed 40, F0 on, another cab ignored, `<!>` stops it).
- `test_tracks`: output modes and `<=>`; power per output (`<1 MAIN>` includes DC, `<0 B>`); DC duty
  from a cab's speed (start duty, full, reverse, `DCX`, e-stop); `<JI>`/`<JG>`; the trip after 10 ms over
  the limit or on a driver fault, the back-off 1, 2, 4, 8, 16 s, the reset after 10 s clean, and power-off
  clearing a trip.
- `test_loco_decoder`: the decoder node's logic: its address only (short and long), 128- and 28-step speeds,
  e-stop (its own and broadcast), reset, every function group; service mode (only after a reset, only
  on the second identical packet and only once, verify/write byte and bit, CV1/17/18/29 changing the
  address, CV7/8 read-only, unknown CVs never answered).
- `test_prog`: the programming track. On its own: the packet sequence of each step (reset ×3, packet ×5,
  reset ×1 or ×6; 20 resets after power-on), the ACK debounce (2 ms isn't one, 3 ms is), the current
  baseline, the grace time, abort, the step timeout, range checks. Then **the whole loop**: station →
  PROG packets → bit stream timed from the real bit lengths → `dcc_decode` → the decoder node's
  `loco_decoder` in service mode → a 6 ms ACK on the pin, or as +75 mA of current → back into the
  station → the reply. Run four times: ACK by pin or by current, with no delay or with a 96-bit RMT
  buffer between the packet source and the wire. Checks `<R 1>` → `<v 1 3>`, `<W 1 5>`, `<R>` → `<r 5>`,
  `<W 1225>` and `<R>` → `<r 1225>`, `<W 3>`, the callback forms, `<V>` right and wrong guesses (byte and
  bit), `<B>`, a CV the decoder hasn't got, a read-only CV, no decoder at all, `<X>` while busy, the
  output already on or switched off part way, JOINed, no PROG output, PROG on output A, bad arguments,
  `<D PROG>`.
- `test_loco_decoder` (fake decoder, 2 Dec): CV defaults, the speed curve (Vstart/Vmid/Vhigh and the
  CV67–94 table), momentum timing (CV3 = 10 → stop to full in 8.93 s, CV4 = 5 → full to stop in 4.45 s;
  NMRA gives 8.96 and 4.48), a reversal going through zero, e-stop, CV29 bit 0, consist (CV19), POM (on the
  second copy only, once, broken by another packet to the same loco, long addresses), the CV8 reset.
  `test_station` sends `<w>`/`<b>` through the scheduler into the fake decoder and checks the four
  copies go out back to back.
- `test_turnouts` (phase 5, 2 Dec; 70 checks): `dcc_accessory_parse()` against the encoder; every
  `<T>` definition form (DCC, linear 1 → 1/0 and 2044 → 511/3, SERVO with and without a profile, VPIN,
  the old forms), the examine replies, range errors; throwing (DCC: exactly on, on, on, off, even with a
  loco being refreshed; SERVO/VPIN: no packet); redefine and delete; `<a>` in all its forms; `<E>`, `<e>`
  and the 2 s save timing; pack → load round trips and refusing damaged or old blobs; `<D ROSTER>`; the
  32-turnout and 16-loco limits.
  **It found a phase 2 bug:** the scheduler spaces out a queued packet's repeats, so the 'off' packet
  went out between the 'on's (on, off, on, on) and a turnout ended with its coil on. The 'on's now go
  as a burst, as DCC-EX sends them.
- `test_layout_mqtt` (phase 5): station commands through `layout_mqtt` as `mqtt_link.c` wires them:
  a servo turnout's name, settings and state; throwing publishes only the state; a VPIN turnout; a DCC
  one publishes no settings; deleting clears all four retained topics.
- `compare_with_bridge.py`: the MQTT mapping against dccex_mqtt_bridge.py (see MQTT above).
- `compare_with_sim.py`: sends 46 commands (good and bad) to
  [dccex_sim.py](https://github.com/KK4HFJ/dccex-panelworks) and to this station, and checks every reply
  matches. The simulator's replies were checked against CommandStation-EX's source.

## License

MIT. Steve Spence, KK4HFJ. Not affiliated with DCC-EX, and contains no DCC-EX code.
