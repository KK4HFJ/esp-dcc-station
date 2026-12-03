# dcc-decoder-node

A second ESP32 (tested target: a classic ESP32 DevKit) that listens to esp-dcc-station's DCC signal on
one wire and acts like a loco decoder: a **fake decoder** to test against when there's no real one
on the bench. No booster, no track: the station's output is 3.3 V logic.

- Answers address 3 by default (`idf.py menuconfig` → dcc-decoder-node).
- A ULN2003 + 28BYJ-48 stepper is the motor. It follows the decoder's own motor output (step 126 at
  full output ≈ 800 half-steps/s, about 12 RPM), so the CVs below change how it runs. An emergency stop
  stops it at once. The coils are switched off when it stops.
- **The CVs a real decoder uses (NMRA S-9.2.2), with their real effect** (2 Dec 2026):

| CV | What | Default |
|---|---|---|
| 1 | short address (1–127) | 3 (menuconfig) |
| 2, 6, 5 | Vstart, Vmid, Vhigh: the speed curve (0–255; 0 or 1 in CV5/CV6 = the default) | 0, 0, 0 (a straight line) |
| 3, 4 | acceleration, deceleration: each step takes CV × 0.896 s / 126, so 10 = about 9 s from stop to full | 0, 0 |
| 7, 8 | version (1), manufacturer (13 = DIY): read-only. **Writing 8 to CV8 resets every CV** | |
| 17, 18 | long address (used when CV29 bit 5 is set) | |
| 19 | consist address (bits 0–6; bit 7 = runs reversed in the consist). Set: speed and direction come from the consist address; functions stay on its own | 0 |
| 29 | bit 0 motor reversed; bit 4 use the speed table; bit 5 long address | 6 |
| 67–94 | speed table (28 entries, used when CV29 bit 4 is set) | a straight line, 9…255 |
| 105, 106 | user ID (for JMRI) | 0 |

  Any other CV gets no answer, so the station reads it as -1. A reversal slows to zero (CV4) before
  speeding up the other way (CV3), as a real decoder does.
- **Programming on the main (POM):** `<w 3 3 25>` from the station sets CV3 while it runs, `<b 3 29 0 1>`
  sets one bit. The decoder acts on the second identical packet (the station sends four back to back) and
  prints `POM: CV3 now 25`. There's no reply: the main can't answer without RailCom.
- F0 lights the DevKit's blue LED (GPIO 2), F1 an LED on GPIO 23.
- Stops if the signal disappears for 1.5 s.
- **Accessory packets (phase 5):** it's a fake accessory decoder too. Every change is printed:
  `accessory 25/2 (linear 99): output 1 on`, then `... output 1 off` (the station sends 'on' three
  times, then 'off'). An LED on `DECODER_ACC_GPIO` (menuconfig; -1 = none) shows one turnout, at
  linear address `DECODER_ACC_ADDRESS` (default 99): on when thrown.
- Prints every change (`cab 3: speed 40 forward, F0 on, F1 off`) and a packet count every 10 s.
- **Service mode (phase 4b):** on the station's programming track it answers verify and write packets
  for the CVs above and says "yes" with a 6 ms high pulse on its ACK line (GPIO 18), as a real decoder
  does with its motor current. A change takes effect at once, and all CVs are saved in NVS 2 s after
  programming (service mode or POM) stops, so the flash write can't land in the middle of a sequence.
  The saved CVs win over menuconfig's address: `idf.py erase-flash`, or `<W 8 8>` (factory reset) from
  the station, puts it back.
- The capture interrupt is IRAM-safe (`CONFIG_MCPWM_ISR_IRAM_SAFE`, added 2 Dec 2026), so it keeps
  counting edges while NVS writes the CVs. An existing `sdkconfig` keeps its old setting: delete it (or
  set it in menuconfig → Component config → ESP-Driver: MCPWM) before building.

| From | To (decoder node) |
|---|---|
| station DCC out (S3 GPIO 10) | **1 kΩ** → GPIO 19 |
| station GND | GND |
| ULN2003 IN1–IN4 | GPIO 13, 14, 27, 33 |
| ULN2003 + / − | 5V (VIN) / GND |
| GPIO 18 (ACK line) | **1 kΩ** → station PROG_ACK_GPIO (S3 GPIO 13) |

For programming, the DCC input listens to the PROG output's PH pin (S3 GPIO 7 for output B) instead of
GPIO 10.

**Put a 1 kΩ resistor in series in each signal wire between the two boards** (and keep the GND wire).
Without them, board B (the station) crashed four times in an hour while idle, each 6–9 minutes after
boot. Each time its timer (SYSTIMER) stopped counting: an interrupt-watchdog or task-watchdog reset,
with garbled serial output. With relay1 unplugged it ran 84 minutes clean, and with the resistors 93
minutes clean (3 Dec 2026). Each board drives a pin of the other. When one resets or powers up first,
the other can push current through its input's protection diode, and that disturbed the S3's clock. 1 kΩ
limits that current to about 3 mA, and the DCC signal and the ACK pulse pass through it unchanged.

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


## On real track: a current ACK (planned for the DRV8874, end of January 2027; untested)

With an H-bridge, the station reads a decoder's ACK from the PROG output's current (60 mA over the
baseline for 3 ms or more). The fake decoder can make that real pulse instead of using the ACK wire:

- **Signal in:** a 6N137 optocoupler. Its LED goes across the two rails through a 1 kΩ resistor, with a
  1N4148 reversed across the LED. Its output (pulled up to 3.3 V) goes to GPIO 19. It sees one
  polarity, but the edges still come at every half-bit, which is all the decoder needs. The ESP32 stays
  on USB power and is isolated from the track.
- **ACK load:** the same GPIO 18 drives a MOSFET-output solid-state relay (a "PhotoMOS" rated AC/DC,
  ≥ 30 V, ≥ 200 mA, for example Panasonic AQY212EH; check the datasheet) through a 1 kΩ resistor. Its
  output switches a 150 Ω, 1 W resistor across the rails. At 12 V that's 80 mA for 6 ms. It stays
  isolated, and an AC/DC relay doesn't care about the track polarity.
- Then remove the ACK wire, `<D ACK LIMIT 60>` on the station, and `<R 1>` should still give `<v 1 3>`,
  now through the DRV8874's current sense (`<D PROG>` shows the peak).
