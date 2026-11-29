// tracks.c: see tracks.h.
#include "tracks.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void tracks_init(tracks_t *ts) {
  memset(ts, 0, sizeof *ts);
  ts->t[0].mode = TRACK_MAIN;
  ts->t[1].mode = TRACK_PROG;
  ts->limit_ma = 3000;          // DCC-EX's defaults; the firmware sets its board's from menuconfig
  ts->limit_prog_ma = 250;
  ts->dc_min_pm = 150;
  ts->dc_max_pm = 1000;
}

const char *track_mode_name(track_mode_t m) {
  switch (m) {
    case TRACK_MAIN: return "MAIN";
    case TRACK_PROG: return "PROG";
    case TRACK_DC:   return "DC";
    case TRACK_DCX:  return "DCX";
    default:         return "NONE";
  }
}

char track_letter(int i) { return (char)('A' + i); }

int track_index(const char *w) {
  if (!w || !w[0] || w[1]) return -1;
  int i = w[0] - 'A';
  return (i >= 0 && i < TRACKS) ? i : -1;
}

bool track_parse(const char *mode, const char *cab, track_mode_t *m, uint16_t *c) {
  *c = 0;
  if (!mode) return false;
  if (!strcmp(mode, "MAIN")) *m = TRACK_MAIN;
  else if (!strcmp(mode, "PROG")) *m = TRACK_PROG;
  else if (!strcmp(mode, "NONE") || !strcmp(mode, "OFF")) *m = TRACK_NONE;
  else if (!strcmp(mode, "DC") || !strcmp(mode, "DCX")) {
    *m = mode[2] ? TRACK_DCX : TRACK_DC;
    if (!cab) return false;
    char *end;
    long v = strtol(cab, &end, 10);
    if (!cab[0] || *end || v < 1 || v > 10239) return false;
    *c = (uint16_t)v;
    return true;
  } else return false;
  return cab == NULL;
}

bool track_parse_text(const char *text, track_mode_t *m, uint16_t *c) {
  char buf[24], *cab = NULL;
  snprintf(buf, sizeof buf, "%s", text);
  char *sp = strchr(buf, ' ');
  if (sp) { *sp = 0; cab = sp + 1; while (*cab == ' ') cab++; if (!*cab) cab = NULL; }
  return track_parse(buf, cab, m, c);
}

void track_line(const tracks_t *ts, int i, char *out, size_t n) {
  const track_t *t = &ts->t[i];
  if (t->mode == TRACK_DC || t->mode == TRACK_DCX)
    snprintf(out, n, "<= %c %s %u>\n", track_letter(i), track_mode_name(t->mode), t->cab);
  else
    snprintf(out, n, "<= %c %s>\n", track_letter(i), track_mode_name(t->mode));
}

bool track_is_main_like(track_mode_t m) { return m == TRACK_MAIN || m == TRACK_DC || m == TRACK_DCX; }

int track_limit(const tracks_t *ts, int i) {
  return ts->t[i].mode == TRACK_PROG ? ts->limit_prog_ma : ts->limit_ma;
}

bool track_live(const track_t *t) { return t->on && !t->tripped && t->mode != TRACK_NONE; }

int track_dc_duty(const tracks_t *ts, int i, uint8_t speed_byte, bool *forward) {
  bool fwd = (speed_byte & 0x80) != 0;
  *forward = ts->t[i].mode == TRACK_DCX ? !fwd : fwd;
  int code = speed_byte & 0x7F;
  if (code < 2) return 0;                         // stop, e-stop
  int step = code - 1;                            // 1..126
  return ts->dc_min_pm + (ts->dc_max_pm - ts->dc_min_pm) * (step - 1) / 125;
}

static bool reached(uint32_t now, uint32_t when) { return (int32_t)(now - when) >= 0; }

uint32_t track_backoff_ms(int tries) { return 1000u << (tries < 1 ? 0 : tries > 5 ? 4 : tries - 1); }

track_event_t tracks_sample(tracks_t *ts, int i, int ma, bool fault, uint32_t now_ms) {
  track_t *t = &ts->t[i];
  t->fault = fault;
  if (!t->on || t->mode == TRACK_NONE) {          // switched off: nothing to watch, trip cleared
    t->tripped = t->over = false;
    return TRACK_EV_NONE;
  }
  if (t->tripped) {
    if (!reached(now_ms, t->retry_at)) return TRACK_EV_NONE;
    t->tripped = t->over = false;
    return TRACK_EV_RETRY;
  }
  if (ma > track_limit(ts, i) || fault) {
    if (!t->over) { t->over = true; t->over_since = now_ms; }
    if (now_ms - t->over_since >= TRACK_TRIP_MS) {
      // Back to a 1 s back-off if it ran clean for TRACK_CLEAN_MS after the last retry.
      bool clean = t->tries == 0 || now_ms - t->retry_at > TRACK_CLEAN_MS;
      t->tries = clean ? 1 : (uint8_t)(t->tries < 250 ? t->tries + 1 : 250);
      t->tripped = true;
      t->over = false;
      t->last_trip = now_ms;
      t->retry_at = now_ms + track_backoff_ms(t->tries);
      return TRACK_EV_TRIPPED;
    }
  } else {
    t->over = false;
  }
  return TRACK_EV_NONE;
}
