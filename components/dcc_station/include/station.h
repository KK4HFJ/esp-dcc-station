// station.h: the DCC-EX native protocol (<...> commands), the station's state, and what it
// tells its clients. Plain C (tested on a PC, and checked line for line against
// dccex_sim.py, which was checked against CommandStation-EX 5.x).
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "scheduler.h"
#include "tracks.h"

#define STATION_MAX_TURNOUTS 32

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
} station_io_t;

typedef struct {
  int id;
  uint16_t addr;                   // DCC accessory board address 0-511
  uint8_t sub;                     // port 0-3
  bool thrown;
  char desc[40];
} station_turnout_t;

typedef struct {
  uint16_t cab;
  const char *name;
  const char *functions;           // "Headlight/Bell/*Horn/..." (* = momentary)
} station_roster_t;

typedef struct {
  scheduler_t *sched;
  station_io_t io;
  bool main_on, prog_on, joined;  // main_on: any MAIN/DC output on; prog_on: any PROG output on
  tracks_t tracks;
  station_turnout_t turnouts[STATION_MAX_TURNOUTS];
  int nturnouts;
  const station_roster_t *roster;
  int nroster;
  char board[24];                  // "ESP32-S3"
} station_t;

// A per-client line assembler: feed it bytes, it calls station_command() per <...>.
typedef struct {
  char buf[160];
  int n;
  bool in;
} station_parser_t;

void station_init(station_t *st, scheduler_t *s, const station_io_t *io, const char *board);
void station_command(station_t *st, int client, const char *body);   // body without < >
void station_feed(station_t *st, station_parser_t *p, int client, const char *data, int len);
