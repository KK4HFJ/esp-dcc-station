// station.c: see station.h. Command and reply formats follow CommandStation-EX 5.x
// (DCCEXParser.cpp, CommandDistributor.cpp), as dccex_sim.py does.
#include "station.h"
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Clients (JMRI, Engine Driver, the PanelWorks panel) recognise a DCC-EX station by the
// "DCC-EX V-x.y.z" at the start of the <i...> reply and pick protocol features by the
// version. This speaks the 5.x protocol, so it says so; the rest of the line says what it is.
#define PROTOCOL_VERSION "5.6.6"
#define STATION_VERSION  "0.2.0"

static const station_roster_t default_roster[] = {
    {3, "SP 4449 GS-4", "Headlight/Bell/*Whistle/*Short whistle/Steam/Cab light"},
    {1225, "BNSF 1225 GP38-2", "Headlight/Bell/*Horn/Dynamic brake/Ditch lights/Cab light"},
};

static void add_turnout(station_t *st, int id, int addr, int sub, const char *desc) {
  if (st->nturnouts >= STATION_MAX_TURNOUTS) return;
  station_turnout_t *t = &st->turnouts[st->nturnouts++];
  t->id = id; t->addr = (uint16_t)addr; t->sub = (uint8_t)sub; t->thrown = false;
  snprintf(t->desc, sizeof t->desc, "%s", desc);
}

void station_init(station_t *st, scheduler_t *s, const station_io_t *io, const char *board) {
  memset(st, 0, sizeof *st);
  st->sched = s;
  st->io = *io;
  snprintf(st->board, sizeof st->board, "%s", board);
  st->trip_main_ma = 3000;
  st->trip_prog_ma = 250;
  st->roster = default_roster;
  st->nroster = (int)(sizeof default_roster / sizeof default_roster[0]);
  // The demo layout's turnouts (as in dccex_sim.py and layout_sim/layout.json)
  add_turnout(st, 1, 25, 0, "Yard lead");
  add_turnout(st, 2, 25, 1, "Siding");
  add_turnout(st, 3, 25, 2, "Engine house");
  add_turnout(st, 4, 25, 3, "Siding west");
  add_turnout(st, 5, 26, 0, "Yard track 2");
}

// ---- output helpers -------------------------------------------------------------------
static void reply(station_t *st, int c, const char *text) { if (st->io.reply) st->io.reply(st->io.ctx, c, text); }
static void bcast(station_t *st, const char *text) { if (st->io.broadcast) st->io.broadcast(st->io.ctx, text); }

static void loco_line(station_t *st, uint16_t cab, char *out, size_t n) {
  uint8_t sp; uint32_t fm;
  if (sched_get(st->sched, cab, &sp, &fm)) snprintf(out, n, "<l %u 0 %u %lu>\n", cab, sp, (unsigned long)fm);
  else snprintf(out, n, "<l %u -1 128 0>\n", cab);
}

static void broadcast_power(station_t *st) {
  char out[160];
  int n = snprintf(out, sizeof out, "<p%d A>\n<p%d B>\n", st->main_on, st->prog_on);
  int on = st->main_on + st->prog_on;
  if (on == 0) n += snprintf(out + n, sizeof out - n, "<p0>\n");
  else if (on == 2) n += snprintf(out + n, sizeof out - n, "<p1>\n");
  if (st->joined) n += snprintf(out + n, sizeof out - n, "<p1 JOIN>\n");
  else {
    if (st->main_on) n += snprintf(out + n, sizeof out - n, "<p1 MAIN>\n");
    if (st->prog_on) n += snprintf(out + n, sizeof out - n, "<p1 PROG>\n");
  }
  bcast(st, out);
  if (st->io.power) st->io.power(st->io.ctx, st->main_on, st->prog_on);
}

static void turnout_states(station_t *st, int c) {
  char line[24];
  for (int i = 0; i < st->nturnouts; i++) {
    snprintf(line, sizeof line, "<H %d %d>\n", st->turnouts[i].id, st->turnouts[i].thrown);
    reply(st, c, line);
  }
}

static station_turnout_t *turnout(station_t *st, int id) {
  for (int i = 0; i < st->nturnouts; i++) if (st->turnouts[i].id == id) return &st->turnouts[i];
  return NULL;
}

// Split "t 3 40 1" into words. Returns count.
static int words(char *s, char *w[], int max) {
  int n = 0;
  while (*s && n < max) {
    while (*s && isspace((unsigned char)*s)) s++;
    if (!*s) break;
    w[n++] = s;
    while (*s && !isspace((unsigned char)*s)) s++;
    if (*s) *s++ = 0;
  }
  return n;
}

static bool num(const char *s, long *v) {
  char *end;
  *v = strtol(s, &end, 10);
  return s[0] && *end == 0;
}

// ---- commands -------------------------------------------------------------------------
void station_command(station_t *st, int c, const char *body) {
  char buf[160], out[200];
  snprintf(buf, sizeof buf, "%s", body);
  char *w[8];
  int n = words(buf, w, 8);
  if (!n) return;
  // The opcode is the first character; anything after it in the same word is the first argument
  // (<s>, <JT>, <1 MAIN>, <t 3 40 1>, <F3 0 1> all work).
  char op = w[0][0];
  char *a[8]; int na = 0;
  if (w[0][1]) a[na++] = w[0] + 1;
  for (int i = 1; i < n && na < 8; i++) a[na++] = w[i];
  long v[4];

  switch (op) {
    case 's':
      snprintf(out, sizeof out, "<iDCC-EX V-%s / %s / esp-dcc-station G-%s>\n", PROTOCOL_VERSION, st->board, STATION_VERSION);
      reply(st, c, out);
      broadcast_power(st);
      turnout_states(st, c);
      return;

    case '1': case '0': {
      bool on = op == '1';
      if (na == 0) { st->main_on = st->prog_on = on; st->joined = false; }
      else if (!strcmp(a[0], "MAIN")) { st->main_on = on; st->joined = st->joined && on; }
      else if (!strcmp(a[0], "PROG")) { st->prog_on = on; st->joined = false; }
      else if (!strcmp(a[0], "JOIN") && on) { st->main_on = st->prog_on = st->joined = true; }
      else { reply(st, c, "<X>\n"); return; }
      broadcast_power(st);
      return;
    }

    case 't': {
      for (int i = 0; i < na && i < 4; i++) if (!num(a[i], &v[i])) { reply(st, c, "<X>\n"); return; }
      if (na == 1) { loco_line(st, (uint16_t)v[0], out, sizeof out); reply(st, c, out); return; }
      if (na == 4) { v[0] = v[1]; v[1] = v[2]; v[2] = v[3]; na = 3; }   // old <t reg cab speed dir>
      if (na != 3 || v[1] < -1 || v[1] > 126 || (v[2] != 0 && v[2] != 1) || v[0] <= 0 || v[0] > 10239) {
        reply(st, c, "<X>\n");
        return;
      }
      uint8_t sb = dcc_speed_byte((int)v[1], v[2] == 1, v[1] < 0);
      if (!sched_set_speed(st->sched, (uint16_t)v[0], sb)) { reply(st, c, "<X>\n"); return; }
      loco_line(st, (uint16_t)v[0], out, sizeof out);
      bcast(st, out);
      return;
    }

    case 'F': {
      if (na != 3) { reply(st, c, "<X>\n"); return; }
      for (int i = 0; i < 3; i++) if (!num(a[i], &v[i])) { reply(st, c, "<X>\n"); return; }
      if (v[0] <= 0 || v[0] > 10239 || v[1] < 0 || v[1] > 28 ||
          !sched_set_function(st->sched, (uint16_t)v[0], (int)v[1], v[2] != 0)) {
        reply(st, c, "<X>\n");
        return;
      }
      loco_line(st, (uint16_t)v[0], out, sizeof out);
      bcast(st, out);
      return;
    }

    case '!':
      sched_estop_all(st->sched);
      for (int i = 0; i < SCHED_MAX_LOCOS; i++) {
        uint16_t cab = st->sched->locos[i].cab;
        if (cab) { loco_line(st, cab, out, sizeof out); bcast(st, out); }
      }
      return;

    case '-':                                      // <- cab> forget a loco, <-> forget all
      if (na == 0) sched_forget(st->sched, 0);
      else if (num(a[0], &v[0])) sched_forget(st->sched, (uint16_t)v[0]);
      return;

    case 'T': {
      if (na == 0) { turnout_states(st, c); return; }
      if (!num(a[0], &v[0])) { reply(st, c, "<X>\n"); return; }
      station_turnout_t *t = turnout(st, (int)v[0]);
      if (na == 2 && t) {
        if (!strcmp(a[1], "X")) {
          snprintf(out, sizeof out, "<H %d DCC %u %u %d>\n<H %d %u %u %d>\n", t->id, t->addr, t->sub, t->thrown,
                   t->id, t->addr, t->sub, t->thrown);
          reply(st, c, out);
          return;
        }
        bool thrown;
        if (!strcmp(a[1], "1") || !strcmp(a[1], "T")) thrown = true;
        else if (!strcmp(a[1], "0") || !strcmp(a[1], "C")) thrown = false;
        else { reply(st, c, "<X>\n"); return; }
        t->thrown = thrown;
        dcc_packet_t p;
        if (dcc_accessory(&p, t->addr, t->sub, thrown, true)) sched_queue(st->sched, &p, 3);
        if (dcc_accessory(&p, t->addr, t->sub, thrown, false)) sched_queue(st->sched, &p, 1);
        snprintf(out, sizeof out, "<H %d %d>\n", t->id, t->thrown);
        bcast(st, out);
        return;
      }
      // <T id DCC addr sub> or <T id addr sub>: define (or redefine) a DCC turnout
      int k = (na == 4 && !strcmp(a[1], "DCC")) ? 2 : (na == 3 ? 1 : 0);
      if (k && num(a[k], &v[1]) && num(a[k + 1], &v[2]) && v[1] >= 0 && v[1] <= 511 && v[2] >= 0 && v[2] <= 3) {
        if (!t) {
          if (st->nturnouts >= STATION_MAX_TURNOUTS) { reply(st, c, "<X>\n"); return; }
          add_turnout(st, (int)v[0], (int)v[1], (int)v[2], "");
        } else { t->addr = (uint16_t)v[1]; t->sub = (uint8_t)v[2]; }
        reply(st, c, "<O>\n");
        return;
      }
      reply(st, c, "<X>\n");
      return;
    }

    case 'J': {
      if (na == 0) { reply(st, c, "<X>\n"); return; }
      char what = a[0][0];
      if (what == 'T') {
        if (na == 1) {
          int m = snprintf(out, sizeof out, "<jT");
          for (int i = 0; i < st->nturnouts && m < (int)sizeof out - 8; i++) m += snprintf(out + m, sizeof out - m, " %d", st->turnouts[i].id);
          snprintf(out + m, sizeof out - m, ">\n");
        } else if (num(a[1], &v[0])) {
          station_turnout_t *t = turnout(st, (int)v[0]);
          if (t) snprintf(out, sizeof out, "<jT %d %c \"%s\">\n", t->id, t->thrown ? 'T' : 'C', t->desc);
          else snprintf(out, sizeof out, "<jT %s X>\n", a[1]);
        } else { reply(st, c, "<X>\n"); return; }
        reply(st, c, out);
        return;
      }
      if (what == 'R') {
        if (na == 1) {
          int m = snprintf(out, sizeof out, "<jR");
          for (int i = 0; i < st->nroster; i++) m += snprintf(out + m, sizeof out - m, " %u", st->roster[i].cab);
          snprintf(out + m, sizeof out - m, ">\n");
        } else if (num(a[1], &v[0])) {
          const station_roster_t *r = NULL;
          for (int i = 0; i < st->nroster; i++) if (st->roster[i].cab == v[0]) r = &st->roster[i];
          snprintf(out, sizeof out, "<jR %s \"%s\" \"%s\">\n", a[1], r ? r->name : "", r ? r->functions : "");
        } else { reply(st, c, "<X>\n"); return; }
        reply(st, c, out);
        return;
      }
      if (what == 'I') { reply(st, c, "<jI 0 0>\n"); return; }       // current sensing: phase 4
      if (what == 'G') {
        snprintf(out, sizeof out, "<jG %d %d>\n", st->trip_main_ma, st->trip_prog_ma);
        reply(st, c, out);
        return;
      }
      reply(st, c, "<X>\n");
      return;
    }

    case 'c':
      snprintf(out, sizeof out, "<c CurrentMAIN 0 C Milli 0 %d 1 %d>\n", st->trip_main_ma, st->trip_main_ma);
      reply(st, c, out);
      return;

    case '#':
      snprintf(out, sizeof out, "<# %d>\n", SCHED_MAX_LOCOS);
      reply(st, c, out);
      return;

    case 'D': {
      const char *args = body + 1;
      while (*args == ' ') args++;
      if (st->io.diag && st->io.diag(st->io.ctx, c, args)) return;
      reply(st, c, "<X>\n");
      return;
    }

    default:
      reply(st, c, "<X>\n");
  }
}

void station_feed(station_t *st, station_parser_t *p, int client, const char *data, int len) {
  for (int i = 0; i < len; i++) {
    char ch = data[i];
    if (ch == '<') { p->in = true; p->n = 0; continue; }
    if (!p->in) continue;
    if (ch == '>') {
      p->buf[p->n] = 0;
      p->in = false;
      station_command(st, client, p->buf);
      continue;
    }
    if (p->n < (int)sizeof p->buf - 1) p->buf[p->n++] = ch;
    else p->in = false;                            // too long: drop it
  }
}
