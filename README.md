# esp-dcc-station

A DCC command station for the **ESP32 and ESP32-S3**, written for **ESP-IDF** (no Arduino). It's
written fresh from the NMRA DCC standards and speaks the
[DCC-EX](https://dcc-ex.com) native `<...>` protocol, so the
[PanelWorks desk panel](https://github.com/KK4HFJ/dccex-panelworks), JMRI and Engine Driver can drive
it. MQTT is built in, using the same `layout/...` topics as
[dccex_mqtt_bridge](https://github.com/KK4HFJ/dccex-panelworks/tree/main/mqtt).

Why: EX-CommandStation runs only on the classic ESP32-WROOM-32 and is built on the Arduino core.
This runs on the S3 too, and is small enough to read. It's part of the *Connected Layout* book.

**Status: phase 1 of 5 done. It makes a clean DCC signal and checks it. It doesn't drive a layout yet.**

| Phase | | |
|---|---|---|
| 1 | Packets, the RMT waveform, loopback self-test | **done**: tested on an ESP32-S3, 28 Nov 2026 |
| 2 | Scheduler, DCC-EX protocol on TCP 2560 and USB | |
| 3 | MQTT; a second ESP32 as a logic-level decoder (LED + ULN2003 stepper as the "motor") | |
| 4 | Track power, current sense and trip, programming track with ACK | |
| 5 | Turnouts and accessories, roster in NVS | |

The design is in [docs/DESIGN.md](docs/DESIGN.md).

## How the signal is made

Each DCC bit is one symbol of the ESP32's RMT peripheral at 1 MHz: a 1 is 58 µs high + 58 µs low, a 0 is
100 + 100 µs (NMRA S-9.1). One transmission is started and never ends: RMT's *simple encoder* asks for
more symbols as its buffer drains, and gets them straight from the packet stream, so there are no
gaps between packets.

## Phase 1: build and self-test

Needs **ESP-IDF 5.3 or later**.

```bash
idf.py set-target esp32s3        # or esp32
idf.py build flash monitor
```

Put a jumper wire from the DCC output to the loopback input:

| Chip | DCC out | Loopback in |
|---|---|---|
| ESP32-S3 | GPIO 10 | GPIO 11 |
| Classic ESP32 | GPIO 18 | GPIO 19 |

It sends cab 3 at speed step 40 with F0 on, cab 1225 stopped, a turnout command, an e-stop and idles,
round and round. Every 30 s it reads 3 s of its own signal back, decodes it, and prints:

```
--- DCC loopback self-test (GPIO 10 -> GPIO 11) ---
packets decoded   ...
'1' half-bits     58..58 us (NMRA 52-64, want 58)
'0' half-bits     100..100 us (NMRA >= 90, want 100)
bad half-bits     0   checksum errors 0   framing errors 0 ...
RESULT            PASS
```

PASS needs every half-bit within ±3 µs, every kind of packet decoded back exactly, and no errors.
No booster, H-bridge or track is involved: the output is 3.3 V logic.

**Tested 28 Nov 2026** on an ESP32-S3 DevKitC-1 with ESP-IDF 5.4.2: builds with no warnings, and three
self-tests in a row passed. Each decoded about 392 packets from 3 s of continuous signal, every
half-bit exactly 58 or 100 µs, no errors of any kind. Since a gap between packets would show up as a
bad half-bit or a framing error, that also shows the output runs with no gaps.

Notes:
- After flashing over the S3's native USB port the board may sit in the bootloader: press RESET.
- The build uses ESP-IDF's default 2 MB flash setting, which is fine for any larger board.
- A board wired through its UART port instead: `idf.py menuconfig` → Component config → ESP System
  Settings → Channel for console output → Default UART.
- The classic ESP32 build is written but not tested on hardware yet.

## Host tests

The packet builder, the bit stream and the decoder (`components/dcc_core`) are plain C, tested on a PC:

```bash
cd test/host
cc -std=c11 -Wall -Wextra -I../../components/dcc_core/include ../../components/dcc_core/*.c test_dcc_core.c -o test_dcc_core
./test_dcc_core
```

They check speed, function, accessory, e-stop, idle and service-mode packets byte for byte; the exact
bit sequence of a packet; a stream → decoder round trip; joining mid-stream half a bit out of step;
±4 µs jitter; a flipped bit caught by the checksum; a stretched half-bit reported; and the long
service-mode preamble.

## License

MIT. Steve Spence, KK4HFJ. Not affiliated with DCC-EX, and contains no DCC-EX code.
