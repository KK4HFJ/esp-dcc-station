// servo_core.h: the servo node's logic (phase 5b), in plain C with no ESP-IDF in it, so it is
// tested on a PC (test/host/test_servo_core.c). The node feeds it the station's MQTT messages and
// calls sc_tick() every 20 ms (one servo frame); it calls back with the pulse width for each output.
//
// What it listens to (the station publishes both, retained):
//   <prefix>/turnout/<id>          C / T  (empty = the turnout was deleted)
//   <prefix>/turnout/<id>/servo    {"vpin":100,"closed":410,"thrown":205,"profile":2}  (empty = deleted)
// A turnout whose vpin is first_vpin .. first_vpin+nout-1 drives output (vpin - first_vpin).
//
// Positions are counts of a 4096-step, 20 ms frame (4.88 us each), as DCC-EX and a PCA9685 use
// them: 205 = 1.0 ms, 410 = 2.0 ms. An LEDC channel at 50 Hz with 12 bits has the same unit.
//
// Profiles (DCC-EX's, from IO_Servo.h): 0 instant, 1 fast (0.5 s end to end), 2 medium (1 s),
// 3 slow (2 s), 4 bounce (our own curve: there in 0.4 s, then two small rebounds; 0.82 s).
// A partial move takes its share of that time (DCC-EX's durations are end to end). Bit 0x80
// (DCC-EX's NoPowerOff) keeps the pulses on after the move; otherwise they stop off_after_ms
// after the servo arrives, so it doesn't buzz holding the points.
// The first move after the node starts (or after an output's turnout is redefined to a new
// vpin) is instant: nobody knows where the arm is, so there's nothing to sweep from.
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SC_MAX_TURNOUTS 32
#define SC_MAX_OUTPUTS 32
#define SC_FRAME_MS 20
#define SC_NO_POWER_OFF 0x80

// out(ctx, output, count): pulse width in counts; 0 = stop the pulses (the servo goes limp).
typedef void (*sc_output_fn)(void *ctx, int out, int count);
// log(ctx, line): one line of text for the console and the node's diag topic.
typedef void (*sc_log_fn)(void *ctx, const char *line);

typedef struct {
  int16_t pos;              // where the pulse is now (counts); -1 = unknown (not driven since start)
  int16_t from, to;
  uint16_t t_ms, dur_ms;    // time into the move, its length
  uint8_t profile;
  bool moving, on;          // on = pulses are going out
  uint16_t hold_ms;         // time since the move ended
  int16_t sent;             // the last count passed to out() (0 = off)
  int turnout;              // the turnout that moved it last (for the log)
} sc_motion_t;

typedef struct {
  int id;
  uint16_t vpin, closed, thrown;
  uint8_t profile;
  char state;               // 0 = not known yet, 'C', 'T'
  bool have_cfg;
} sc_turnout_t;

typedef struct {
  char prefix[32];
  uint16_t first_vpin;
  int nout;
  uint16_t off_after_ms;    // 0 = keep the pulses on
  int16_t min_count, max_count;   // positions are clamped to this (protects the servo's end stops)
  sc_turnout_t t[SC_MAX_TURNOUTS];
  int nt;
  sc_motion_t m[SC_MAX_OUTPUTS];
  sc_output_fn out;
  sc_log_fn log;
  void *ctx;
} servo_core_t;

void sc_init(servo_core_t *sc, const char *prefix, uint16_t first_vpin, int nout, uint16_t off_after_ms,
             int16_t min_count, int16_t max_count, sc_output_fn out, sc_log_fn log, void *ctx);
// An MQTT message arrived. Returns true if it was one of ours (a turnout state or servo topic).
bool sc_message(servo_core_t *sc, const char *topic, const char *payload);
// Advance by ms (normally SC_FRAME_MS): moves the servos and calls out() for any output whose
// pulse width changed.
void sc_tick(servo_core_t *sc, unsigned ms);

// Helpers, exposed for the tests.
// "<prefix>/turnout/<id>" -> kind 0, ".../servo" -> kind 1; returns the id, or -1 if neither.
int sc_topic(const char *prefix, const char *topic, int *kind);
// {"vpin":..,"closed":..,"thrown":..,"profile":..} in any order, spaces allowed; all four needed.
bool sc_parse_servo(const char *json, uint16_t *vpin, uint16_t *closed, uint16_t *thrown, uint8_t *profile);
// Full move time for a profile, ms (bounce: its curve's length).
unsigned sc_profile_ms(uint8_t profile);
