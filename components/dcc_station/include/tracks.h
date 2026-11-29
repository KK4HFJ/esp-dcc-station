// tracks.h: the station's track outputs (phase 4), like DCC-EX's TrackManager. Plain C
// (tested on a PC); main/tracks_hw.c drives the pins.
//
// Each output (A, B) is one H-bridge and can be, at run time:
//   MAIN     the DCC signal from the scheduler
//   PROG     the programming track (service mode: phase 4b; until then it's only powered when
//            JOINed, and then carries MAIN)
//   DC cab   PWM: duty from cab's speed step, polarity from its direction (DCX: reversed),
//            so a DC block is driven exactly like a loco: <t cab speed dir>
//   NONE     off
// Commands: <= A MAIN>, <= B DC 2>, <= A NONE>, <=> lists them.
//
// Overload: an output over its limit (or with the driver's fault pin low) for TRIP_MS is
// switched off, then tried again after 1, 2, 4, 8, 16, 16... s. A clean 10 s resets the
// back-off. Switching the output's power off clears a trip.
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define TRACKS          2
#define TRACK_TRIP_MS   10
#define TRACK_CLEAN_MS  10000

typedef enum { TRACK_NONE, TRACK_MAIN, TRACK_PROG, TRACK_DC, TRACK_DCX } track_mode_t;

typedef struct {
  track_mode_t mode;
  uint16_t cab;                 // DC / DCX: which cab drives it
  bool on;                      // power, as commanded
  // measured (the hardware task writes these)
  int ma;                       // latest current, smoothed
  bool fault;                   // the driver's fault pin
  // overload state (tracks_sample)
  bool tripped;
  bool over;
  uint32_t over_since, retry_at, last_trip;
  uint8_t tries;
} track_t;

typedef struct {
  track_t t[TRACKS];
  int limit_ma;                 // MAIN and DC outputs
  int limit_prog_ma;            // PROG outputs
  int dc_min_pm, dc_max_pm;     // DC duty at speed step 1 and 126, in parts per 1000
} tracks_t;

typedef enum { TRACK_EV_NONE, TRACK_EV_TRIPPED, TRACK_EV_RETRY } track_event_t;

void tracks_init(tracks_t *ts);                     // A = MAIN, B = PROG, all off (DCC-EX's default)
const char *track_mode_name(track_mode_t m);
char track_letter(int i);                           // 0 -> 'A'
int track_index(const char *w);                     // "A" -> 0, -1 if not an output

// Parse "MAIN", "PROG", "NONE", "DC 3", "DCX 3" (words already split). Returns false if invalid.
bool track_parse(const char *mode, const char *cab, track_mode_t *m, uint16_t *c);
// "MAIN" or "DC 1" from one string (menuconfig defaults).
bool track_parse_text(const char *text, track_mode_t *m, uint16_t *c);

// "<= A MAIN>\n" / "<= B DC 2>\n"
void track_line(const tracks_t *ts, int i, char *out, size_t n);

bool track_is_main_like(track_mode_t m);            // MAIN, DC, DCX: powered by <1 MAIN>
int track_limit(const tracks_t *ts, int i);

// Is the output driving the track right now (commanded on, not tripped, not NONE)?
bool track_live(const track_t *t);

// DC drive from the cab's DCC speed byte (bit 7 forward; 0 stop, 1 e-stop, 2-127 = step 1-126).
// Returns the duty in parts per 1000 and sets *forward (DCX already reversed).
int track_dc_duty(const tracks_t *ts, int i, uint8_t speed_byte, bool *forward);

// The wait before retry number `tries` (1 s, 2, 4, 8, then 16 s).
uint32_t track_backoff_ms(int tries);

// Feed one current sample (every ~1 ms). Updates the trip state.
track_event_t tracks_sample(tracks_t *ts, int i, int ma, bool fault, uint32_t now_ms);
