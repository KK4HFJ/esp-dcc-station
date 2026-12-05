// crossing_core.h: the grade crossing's logic (phase 5c), plain C with no ESP-IDF in it, tested on a
// PC (test/host/test_crossing_core.c). Design: claude/grade-crossing-design.md in the Project.
//
// Three IR sensors between the rails: A (approach, side a), I (island, at the road), B (approach,
// side b). The node feeds sensor changes, MQTT link changes and mode commands in, calls cx_tick()
// every 20 ms, and drives the lamps, bell and gate from cx.out.
//
// Prototype rules (MUTCD Part 8, 49 CFR 234): the two red lamps flash alternately, 35-65 flashes per
// minute each, equal on-time; the gate starts down no sooner than 3 s after the lamps start; when
// the train has cleared, the gate goes up first and only then do the lamps stop; gates fail safe
// in the down position.
#pragma once
#include <stdbool.h>
#include <stdint.h>

enum { CX_A = 0, CX_I = 1, CX_B = 2 };
typedef enum { CX_IDLE, CX_FLASHING, CX_LOWERING, CX_DOWN, CX_RAISING } cx_state_t;
typedef enum { CX_AUTO, CX_ON, CX_OFF } cx_mode_t;

typedef struct {
  unsigned clear_ms;        // a sensor reads clear only after this long uncovered (gaps between cars): 2000
  unsigned gate_delay_ms;   // lamps on -> gate starts down: 3000 (never less: MUTCD)
  unsigned lower_ms;        // gate travel down: 4000 (a model has little warning time)
  unsigned raise_ms;        // gate travel up: 6000 (MUTCD: 12 s or less)
  unsigned release_ms;      // activated from A/B but nothing at the road this long: release: 60000
  unsigned flashes_per_min; // per lamp, 35-65: 45
  unsigned bell_period_ms;  // one bell strike every: 300
  unsigned bell_strike_ms;  // buzzer on per strike: 60
  bool bell_quiet_when_down;
  unsigned failsafe_ms;     // MQTT lost this long -> activate (0 = off): 30000
  unsigned stuck_ms;        // a sensor covered this long is reported: 600000
  unsigned gate_off_ms;     // gate pulses stop this long after reaching up (0 = keep): 500
  int16_t gate_up, gate_down;   // servo counts (4.88 us), already within the servo's safe range
} cx_config_t;

typedef struct {
  bool lamp_l, lamp_r;      // the alternating pair (gate-arm lights wire in parallel)
  bool tip;                 // the gate tip light, steady while active
  bool bell;                // buzzer on/off (strikes)
  int16_t gate;             // servo counts; 0 = no pulses
} cx_out_t;

typedef void (*cx_log_fn)(void *ctx, const char *line);

typedef struct {
  cx_config_t cfg;
  cx_out_t out;
  cx_state_t state;
  cx_mode_t mode;
  // sensors
  bool raw[3], covered[3];
  unsigned clear_for[3], covered_for[3];
  bool stuck_reported[3];
  // detection
  bool det, island_seen;
  int entry;                // CX_A, CX_I, CX_B, or -1
  unsigned det_ms;          // time since the detection started
  bool lockout[3], lock_seen[3];
  unsigned lock_ms[3];
  // link
  bool link_up, failsafe;
  unsigned link_down_ms;
  // timing and the gate
  unsigned st_ms, flash_ms, gate_idle_ms;
  int gate_p;               // 0 = up .. 1000000 = down
  cx_log_fn log;
  void *ctx;
} crossing_t;

void cx_default_config(cx_config_t *c);
void cx_init(crossing_t *cx, const cx_config_t *cfg, cx_log_fn log, void *ctx);
void cx_sensor(crossing_t *cx, int which, bool covered);   // raw reading (gaps and all)
void cx_link(crossing_t *cx, bool up);                      // MQTT connected or not
void cx_set_mode(crossing_t *cx, cx_mode_t m);
bool cx_parse_mode(const char *s, cx_mode_t *m);            // "AUTO" / "ON" / "OFF" (any case)
void cx_tick(crossing_t *cx, unsigned ms);
const char *cx_state_name(cx_state_t s);                    // "idle", "flashing", ...
const char *cx_mode_name(cx_mode_t m);                      // "auto", "on", "off"
// A sensor payload from MQTT: {"covered":true|false,...}, or "1"/"0". Returns -1 if unreadable.
int cx_parse_sensor(const char *payload);
