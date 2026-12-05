# crossing-node: a grade crossing (phase 5c)

One classic ESP32 runs one crossing: two red lamps flashing alternately, a bell, a gate arm with a
steady tip light, worked by IR sensors between the rails. It decides everything itself, so it keeps
working with the PC and the panels off, and reports over MQTT.

It follows the US rules for real crossings (MUTCD Part 8 and 49 CFR 234), as far as a model can:

- the lamps flash **alternately**, **35–65 times a minute each** (45 here), each lit the same time;
- the gate starts down **no sooner than 3 s** after the lamps start;
- when the train has cleared, the gate goes **up first**, then the lamps, gate light and bell stop;
- the gate rises in **12 s or less** (6 s here);
- gates **fail safe down**: if the node loses MQTT for 30 s, it lowers the gate and flashes.

## Detecting the train: IR between the rails

Three sensors (LM393 IR modules looking up between the rails, or the layout simulator's virtual ones):

| Sensor | Where | Does |
|---|---|---|
| **A** | out on side a | a train covering it starts the crossing |
| **I** | at the road (the island) | covered, then clear for 2 s: the train is off the road, gate up |
| **B** | out on side b | the same as A, from the other side |

Why IR and not block current sensing: current sensing sees only what draws current (the loco, lighted
cars, cars with resistor wheelsets), so an ordinary car can still be on the road when the block reads
clear. An IR sensor at the road sees every car.

How a spot sensor knows a train is *leaving*: when a train starts the crossing from A, sensor B is
locked out until that train has passed it (covered, then clear), and the same the other way. A sensor
counts as clear only after **2 s** uncovered, so the gaps between cars don't raise the gate. Run slow
trains? Make that longer than your slowest train takes to cross a coupler gap (menuconfig).

A train that stops short of the road (at a station, say) releases the crossing after **60 s**; it starts
again when the train reaches the road.

**Two tracks on one side** (the demo layout's west side has the main and the siding): give each track
its own sensor and wire their D0 outputs together. LM393 modules have open-collector outputs with a
pull-up, so either one covered pulls the line low.

## Warning time on a model

The prototype gives at least 20 s of warning and has the gate down 5 s before the train arrives. A model
can't, at scale speed: on the demo layout (HO, 4 × 8 ft), sensor A is 86 in from the road. Lamps-on to
gate-down is 3 s + 4 s here, so:

| Train | Warning | Gate down before the train reaches the road |
|---|---|---|
| 32.5 scale mph from side a | 13.1 s | 6.1 s |
| 65 scale mph from side a | 6.5 s | not down (still lowering) |
| 32.5 scale mph from side b (sensor only 32 in out) | 5.0 s | not down |

Those numbers come from the simulator's model (`test/host/crossing_with_sim.py`). The fix is the
prototype's: put the approach sensors farther out, or run slower past the crossing.

## MQTT

| Topic | Payload | Retained |
|---|---|---|
| `layout/crossing/X1/state` | `idle` / `flashing` / `lowering` / `down` / `raising` | yes |
| `layout/crossing/X1/mode` | `auto` / `on` / `off` | yes |
| `layout/crossing/X1/set` | `AUTO` / `ON` (force on, to test) / `OFF` (force off, for track work) | send to it |
| `layout/node/crossing-x1/status` | `online` / `offline` (Last Will) | yes |
| `layout/node/crossing-x1/diag` | log lines | no |
| `layout/sim/ir/X1a`, `X1i`, `X1b` | `{"covered":true}` / `false` (the simulator's sensors) | read |

Each sensor is either a GPIO or one of those simulator topics (menuconfig). With `OFF` the logic still
watches the sensors, so going back to `AUTO` with a train present activates it at once.

## Wiring (bench)

| Part | GPIO |
|---|---|
| Gate servo (SG90; a second gate can share the signal) | 25 (signal through 1 kΩ) |
| Lamp L, lamp R (red LED + 330 Ω each; the gate arm's alternating lights go in parallel) | 26, 27 |
| Gate tip light (red LED + 330 Ω) | 33 |
| Bell (KY-012 active buzzer, struck in short beeps until a DFPlayer bell) | 32 |
| IR sensors A / I / B (LM393 D0), if wired | 34 / 35 / 39 (input-only pins; 3.3 V supply, re-trim the pot) |

## Build

```bash
cd crossing_node
cp ../main/mqtt_ca.pem main/        # the broker's CA, if it uses mqtts (not committed)
idf.py set-target esp32
idf.py menuconfig                   # crossing-node: Wi-Fi, broker, id, sensors, outputs, timing
idf.py build flash monitor
```

## How it's built

- `components/crossing_core` (plain C): sensors with the clear hold, the lockouts, the release, the
  state machine, lamp/bell timing, the gate's travel and the fail-safe. `test/host/test_crossing_core.c`
  (42 checks) and `crossing_with_sim.py` (the simulator's trains replayed through it).
- `crossing_node/main/main.c`: Wi-Fi, esp-mqtt, GPIO and LEDC. One task does everything every 20 ms.
