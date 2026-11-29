# esp-dcc-station

A DCC command station for the **ESP32 and ESP32-S3**, written for **ESP-IDF** (no Arduino). It's
written fresh from the NMRA DCC standards and speaks the
[DCC-EX](https://dcc-ex.com) native `<...>` protocol, so the
[PanelWorks desk panel](https://github.com/KK4HFJ/dccex-panelworks), JMRI and Engine Driver can drive
it. MQTT is built in, using the same `layout/...` topics as
[dccex_mqtt_bridge](https://github.com/KK4HFJ/dccex-panelworks/tree/main/mqtt).

Why: EX-CommandStation runs only on the classic ESP32-WROOM-32 and is built on the Arduino core.
This runs on the S3 too, and is small enough to read. It's part of the *Connected Layout* book.

**Status: phases 1 and 2 of 5 done, tested on an ESP32-S3.** It makes a clean DCC signal and answers the
DCC-EX protocol on USB and Wi-Fi: the PanelWorks desk panel, the MQTT bridge and the layout simulator
run against it. No track power control yet.

| Phase | | |
|---|---|---|
| 1 | Packets, the RMT waveform, loopback self-test | **done**: tested on an ESP32-S3, 28 Nov 2026 |
| 2 | Scheduler, DCC-EX protocol on TCP 2560 and USB | **done**: tested on an ESP32-S3, 29 Nov 2026 |
| 3 | MQTT; a second ESP32 as a logic-level decoder (LED + ULN2003 stepper as the "motor") | |
| 4 | Track power, current sense and trip, programming track with ACK | |
| 5 | Turnouts and accessories, roster in NVS | |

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
on the USB console and on **TCP port 2560**, like a DCC-EX station's Wi-Fi. Point the PanelWorks desk
panel at it (`DCCEX_PORT=socket://<its IP>:2560`, or its COM port), or JMRI, or Engine Driver.

| Command | Reply |
|---|---|
| `<s>` | `<iDCC-EX V-5.6.6 / ESP32-S3 / esp-dcc-station G-0.2.0>`, the power state, `<H id state>` per turnout |
| `<1>` `<0>` `<1 MAIN>` `<0 PROG>` `<1 JOIN>` | broadcast `<p1 A>` ... `<p1 MAIN>` |
| `<t cab speed dir>` / `<t cab>` | broadcast / reply `<l cab 0 speedByte functions>` |
| `<F cab fn 0\|1>` (F0–F28) | broadcast `<l ...>` |
| `<!>` | emergency stop, every loco |
| `<T id 0\|1>`, `<T>`, `<T id DCC addr sub>` | broadcast `<H id 0\|1>`; list; define a turnout |
| `<JT>` `<JT id>` `<JR>` `<JR id>` `<JG>` `<JI>` `<#>` `<c>` | as DCC-EX |
| `<D LOOPBACK>` | self-test (below) |
| `<D STATS>` | packets sent: commands, refresh, idle |

Every change is broadcast to every client, so two panels follow each other. As on a DCC-EX station,
`<s>` also re-broadcasts the power state to everyone.

Why `DCC-EX V-5.6.6` in the `<i>` line: clients recognise a DCC-EX station by that prefix and choose
protocol features by the version. This station speaks that protocol; the rest of the line says what it
really is.

The turnouts and roster start as the [demo layout](https://github.com/KK4HFJ/dccex-panelworks/tree/main/mqtt/layout_sim)'s
(turnouts 1–5, cabs 3 and 1225). Turnouts are sent as DCC accessory packets (coil on three times, then
off). Track power is only reported for now: the H-bridge comes in phase 4.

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

Notes:
- After flashing over the S3's native USB port the board may sit in the bootloader: press RESET.
- The build uses ESP-IDF's default 2 MB flash setting, which is fine for any larger board.
- A board wired through its UART port: `idf.py menuconfig` → Component config → ESP System
  Settings → Channel for console output → Default UART.
- The classic ESP32 build is written but not tested on hardware yet.

## Host tests

Everything that isn't hardware (`components/dcc_core`, `components/dcc_station`) is plain C, tested on a PC:

```bash
cd test/host
I="-I../../components/dcc_core/include -I../../components/dcc_station/include"
cc -std=c11 -Wall -Wextra $I ../../components/dcc_core/*.c test_dcc_core.c -o test_dcc_core && ./test_dcc_core
cc -std=c11 -Wall -Wextra $I ../../components/dcc_core/*.c ../../components/dcc_station/*.c test_station.c -o test_station && ./test_station
cc -std=c11 -Wall -Wextra $I ../../components/dcc_core/*.c ../../components/dcc_station/*.c station_cli.c -o station_cli
python3 compare_with_sim.py path/to/dccex-panelworks/dccex_sim.py ./station_cli
```

- `test_dcc_core`: every kind of packet byte for byte, the exact bit sequence, a stream → decoder round
  trip, joining mid-stream, ±4 µs jitter, a flipped bit, a stretched half-bit, the long service-mode
  preamble.
- `test_station`: idles when there's nothing to do; new commands first, twice; refresh alternating speed
  and functions; two locos sharing it; used function groups kept in the refresh; e-stop first; forget;
  turnout packets (coil on ×3, off ×1); power callback; defining a turnout; and the whole chain from a
  command to decoded packets.
- `compare_with_sim.py`: sends 46 commands (good and bad) to
  [dccex_sim.py](https://github.com/KK4HFJ/dccex-panelworks) and to this station, and checks every reply
  matches. The simulator's replies were checked against CommandStation-EX's source.

## License

MIT. Steve Spence, KK4HFJ. Not affiliated with DCC-EX, and contains no DCC-EX code.
