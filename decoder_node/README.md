# dcc-decoder-node

A second ESP32 (tested target: a classic ESP32 DevKit) that listens to esp-dcc-station's DCC signal on
one wire and acts like a loco decoder. No booster, no track: the station's output is 3.3 V logic.

- Answers address 3 by default (`idf.py menuconfig` → dcc-decoder-node).
- A ULN2003 + 28BYJ-48 stepper is the motor: speed step → step rate (step 126 ≈ 800 half-steps/s,
  about 12 RPM), direction → rotation, with momentum. An emergency stop stops it at once. The coils are
  switched off when it stops.
- F0 lights the DevKit's blue LED (GPIO 2), F1 an LED on GPIO 23.
- Stops if the signal disappears for 1.5 s.
- Prints every change (`cab 3: speed 40 forward, F0 on, F1 off`) and a packet count every 10 s.
- **Service mode (phase 4b):** on the station's programming track it answers verify and write packets
  for CV1, 7, 8, 17, 18 and 29 (7 = version 1, 8 = 13, the NMRA ID for DIY; both read-only) and says
  "yes" with a 6 ms high pulse on its ACK line (GPIO 18), as a real decoder does with its motor current.
  A new address takes effect at once and is saved in NVS 2 s after programming stops (so the flash write
  can't land in the middle of a sequence). The saved CVs win over menuconfig's address: `idf.py
  erase-flash`, or `<W 3>` from the station, puts it back.

| From | To (decoder node) |
|---|---|
| station DCC out (S3 GPIO 10) | GPIO 19 |
| station GND | GND |
| ULN2003 IN1–IN4 | GPIO 13, 14, 27, 33 |
| ULN2003 + / − | 5V (VIN) / GND |
| GPIO 18 (ACK line) | station PROG_ACK_GPIO (S3 GPIO 13) |

For programming, the DCC input listens to the PROG output's PH pin (S3 GPIO 7 for output B) instead of
GPIO 10.

```bash
cd decoder_node
idf.py set-target esp32
idf.py build flash monitor
```

How it decodes: every edge on GPIO 19 is timestamped by the MCPWM capture unit, in hardware, so
interrupt latency adds no jitter (menuconfig can switch back to a GPIO interrupt; on the classic that
put ~0.4 % of half-bits outside the 52–64 µs window under load). The time between edges is a
half-bit (58 µs for a 1, 100 µs for a 0), which `dcc_decode` (shared with the station's self-test)
turns into packets, and `loco_decoder` into speed, direction and functions. Both are tested on a PC
(`test/host`).
