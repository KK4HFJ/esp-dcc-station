// station.h: the DCC-EX native protocol (<...> commands), the station's state, and what it
// tells its clients. Plain C (tested on a PC, and checked line for line against
// dccex_sim.py, which was checked against CommandStation-EX 5.x).
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "scheduler.h"
#include "tracks.h"
#include "prog.h"

#define STATION_MAX_TURNOUTS 32
#define STATION_MAX_ROSTER 16

// What station_take_save() asks main to write to (or erase from) NVS.
#define STATION_SAVE_TURNOUTS 1    // definitions (<E>)
#define STATION_SAVE_STATES   2    // thrown/closed, 2 s after the last change, once definitions are saved
#define STATION_SAVE_ROSTER   4    // <E>
#define STATION_ERASE         8    // <e>: forget the saved turnouts and states

typedef struct {
  // send text to one client (a TCP connection, or the USB console)
  void (*reply)(void *ctx, int client, const char *text);
  // send text to every client
  void (*broadcast)(void *ctx, const char *text);
  // track power changed (the outputs read st->tracks themselves; this is for logging)
  void (*power)(void *ctx, bool main_on, bool prog_on);
  // <D ...> diagnostics; return true if handled
  bool (*diag)(void *ctx, int client, const char *args);
  void *ctx;
  // an output's mode changed (<= ...): save it
  void (*tracks_changed)(void *ctx);
  // a turnout was defined, redefined or deleted (for MQTT; optional)
  void (*turnout_changed)(void *ctx, int id, bool deleted);
} station_io_t;

// DCC: the station sends accessory packets. SERVO and VPIN: no packet; the state (and, for a
// servo, its positions) goes out on MQTT and a node moves it. DCC-EX numbers vpins from 100
// for the first PCA9685 (16 per board).
typedef enum { TURNOUT_DCC, TURNOUT_SERVO, TURNOUT_VPIN } turnout_type_t;

typedef struct {
  int32_t id;                      // 0-32767
  uint8_t type;                    // turnout_type_t
  uint8_t sub;                     // DCC: port 0-3
  uint16_t addr;                   // DCC: accessory board address 0-511
  uint16_t vpin;                   // SERVO, VPIN
  uint16_t closed_pos, thrown_pos; // SERVO: PCA9685 counts 0-4095
  uint8_t profile;                 // SERVO: 0 instant, 1 fast, 2 medium, 3 slow, 4 bounce
  bool thrown;
  char desc[40];
} station_turnout_t;

typedef struct {
  uint16_t cab;
  char name[32];
  char functions[120];             // "Headlight/Bell/*Horn/..." (* = momentary)
} station_roster_t;

typedef struct {
  scheduler_t *sched;
  station_io_t io;
  bool main_on, prog_on, joined;  // main_on: any MAIN/DC output on; prog_on: any PROG output on
  tracks_t tracks;
  station_turnout_t turnouts[STATION_MAX_TURNOUTS];
  int nturnouts;
  station_roster_t roster[STATION_MAX_ROSTER];
  int nroster;
  // NVS (phase 5): definitions are saved by <E>, as in DCC-EX
  bool turnouts_stored;            // saved (or loaded); after that, state changes are saved too
  uint8_t save_mask;               // STATION_SAVE_* / STATION_ERASE, waiting for main
  bool save_now;
  uint32_t save_seq, save_seen_seq, save_changed_ms;
  char board[24];                  // "ESP32-S3"
  // programming track (phase 4b)
  prog_t prog;
  uint32_t now;                    // ms, from station_poll
  int prog_client, prog_track;     // who asked; which output is PROG
  int prog_cb_num, prog_cb_sub;    // JMRI's callback numbers, echoed back
  bool prog_cb, prog_auto_off;     // reply in callback form; power the output off again afterwards
} station_t;

// A per-client line assembler: feed it bytes, it calls station_command() per <...>.
typedef struct {
  char buf[256];
  int n;
  bool in;
} station_parser_t;

void station_init(station_t *st, scheduler_t *s, const station_io_t *io, const char *board);
void station_command(station_t *st, int client, const char *body);   // body without < >
void station_feed(station_t *st, station_parser_t *p, int client, const char *data, int len);
// Every ~1 ms (with the station locked): runs the programming track and sends its answers.
void station_poll(station_t *st, uint32_t now_ms);

// ---- storage (phase 5) ------------------------------------------------------------------
// Call every ~250 ms with the station locked. Returns the STATION_SAVE_* / STATION_ERASE
// bits to act on now (and clears them): at once after <E> or <e>, otherwise 2 s after the
// last change.
uint8_t station_take_save(station_t *st, uint32_t now_ms);
// Blobs for NVS. pack returns the length (0 if buf is too small); load returns false (and
// changes nothing) if the blob is from another version or damaged.
size_t station_pack_turnouts(const station_t *st, uint8_t *buf, size_t n);
bool station_load_turnouts(station_t *st, const uint8_t *buf, size_t len);   // replaces the list
size_t station_pack_states(const station_t *st, uint8_t *buf, size_t n);
bool station_load_states(station_t *st, const uint8_t *buf, size_t len);     // by id; unknown ids ignored
size_t station_pack_roster(const station_t *st, uint8_t *buf, size_t n);
bool station_load_roster(station_t *st, const uint8_t *buf, size_t len);     // replaces the roster
