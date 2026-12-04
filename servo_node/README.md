# servo-node: SERVO turnouts over MQTT (phase 5b)

A classic ESP32 that moves the station's SERVO turnouts. The station sends no DCC packet for a SERVO
turnout; it publishes the turnout's settings and state as retained MQTT topics, and this node does the
rest:

| Topic (retained, from the station) | Payload |
|---|---|
| `layout/turnout/<id>/servo` | `{"vpin":100,"closed":410,"thrown":205,"profile":2}` (empty when the turnout is deleted) |
| `layout/turnout/<id>` | `C` or `T` |

The node drives every turnout whose vpin is one of its own and ignores the rest, so several nodes can
share one station. Because the topics are retained, a node that restarts gets every turnout's
settings and state back as soon as it connects. Nothing about the turnouts is configured on the node.

It publishes `layout/node/<hostname>/status` (`online`, or `offline` as its Last Will) and its log
lines on `layout/node/<hostname>/diag`, so you can watch it without a USB cable:

```bash
mosquitto_sub -h <broker> -t 'layout/node/#' -v
```

## Defining a servo turnout (on the station)

```
<T 10 SERVO 100 205 410 2 "Crossover">     vpin 100, thrown at 205, closed at 410, profile 2
<T 10 T>    <T 10 C>                        throw, close
<E>                                         keep it after a restart
```

That's DCC-EX's form: **thrown position first, then closed**. Positions are counts of 4.88 µs (a 20 ms
frame divided into 4096): 205 = 1.0 ms, 307 = 1.5 ms (center), 410 = 2.0 ms. Profiles are DCC-EX's:

| Profile | Move |
|---|---|
| 0 instant | straight there |
| 1 fast | 0.5 s end to end |
| 2 medium | 1 s |
| 3 slow | 2 s (the prototypical one) |
| 4 bounce | there in 0.4 s, then two small rebounds (0.82 s); meant for semaphores |

A move that starts partway (you close a turnout halfway through throwing it) takes its share of the time
and starts from where the arm is, with no jump. The first move after the node starts is instant: the node
can't know where the arm is, so there's nothing to sweep from. 0.5 s after each move the pulses stop and
the servo goes limp, so it doesn't buzz holding the points (DCC-EX does the same; add 128 to the profile,
DCC-EX's NoPowerOff bit, to keep it powered).

To find a turnout's positions, start near the center and move outward a little at a time. Positions are
clamped to 100–500 (0.49–2.44 ms) by default, so a typing slip can't drive a servo hard into its end stop;
change that in menuconfig if your servo needs more.

## Two ways to drive the servos

**Straight from the ESP32's pins** (the default): one servo per GPIO, up to 8, using the LEDC PWM at 50 Hz
with 12 bits, which gives exactly the PCA9685's 4.88 µs step. The first GPIO in the list is the first vpin
(100), the next is 101, and so on.

**PCA9685 boards** (menuconfig → servo-node → How the servos are driven): 16 servos per board on I2C, one
or two boards. vpins 100–115 are the first board (0x40), 116–131 the second (0x41), as in DCC-EX. The node
probes each address at start and says in its log which vpins it found. *This path is written and
syntax-checked but hasn't been run on hardware yet.*

## Wiring (one SG90, straight from a pin)

| SG90 wire | ESP32 DevKit |
|---|---|
| brown (GND) | GND |
| red (+5 V) | 5V (VIN) pin, with 100–470 µF across 5V and GND at the servo |
| orange (signal) | **1 kΩ →** GPIO 25 |

- An SG90 draws about 100–250 mA while moving and more when stalled. From the DevKit's 5V pin that all
  comes through the USB port, so use a powered hub, keep the capacitor, and watch the node's log for a
  brownout reset during moves. For more than a couple of servos, or MG996R-size ones, use a separate
  5 V supply rated for them, with its GND joined to the ESP32's.
- The 1 kΩ limits the current into the ESP32's pin if the servo's electronics misbehave. It doesn't change
  the signal: the servo's input draws almost nothing.
- Use any output-capable GPIO, but not 34–39 (input only), 6–11 (the flash chip) or the strapping pins 0,
  2, 5, 12, 15 (something pulling on those at power-up can stop the board booting).

## Build

```bash
cd servo_node
cp ../main/mqtt_ca.pem main/        # the broker's CA, if it uses mqtts (not committed)
idf.py set-target esp32
idf.py menuconfig                   # servo-node: Wi-Fi, broker, user, hostname, GPIOs
idf.py build flash monitor
```

Give each node its own hostname (it's also the MQTT client id: two nodes with one id knock each other off
the broker). Every 60 s the console prints the lowest free stack for each task and the heap.

## How it's built

- `components/servo_core` (plain C, no ESP-IDF): the topics, the settings JSON, the move profiles, power-off
  and clamping. Tested on a PC: `test/host/test_servo_core.c`, 38 checks (see the main README).
- `servo_node/main/main.c`: Wi-Fi (as the station's), esp-mqtt, and the two output backends. MQTT messages
  go into a queue; one task applies them and moves the servos every 20 ms, so only that task touches the
  servo state and the outputs.
