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
#define STATION_VERSION  "0.5.1"

static const struct { uint16_t cab; const char *name, *functions; } default_roster[] = {
    {3, "SP 4449 GS-4", "Headlight/Bell/*Whistle/*Short whistle/Steam/Cab light"},
    {1225, "BNSF 1225 GP38-2", "Headlight/Bell/*Horn/Dynamic brake/Ditch lights/Cab light"},
};

static station_turnout_t *add_turnout(station_t *st, int id, int addr, int sub, const char *desc) {
  if (st->nturnouts >= STATION_MAX_TURNOUTS) return NULL;
  station_turnout_t *t = &st->turnouts[st->nturnouts++];
  memset(t, 0, sizeof *t);
  t->id = id; t->type = TURNOUT_DCC; t->addr = (uint16_t)addr; t->sub = (uint8_t)sub;
  snprintf(t->desc, sizeof t->desc, "%s", desc);
  return t;
}

static bool set_roster(station_t *st, uint16_t cab, const char *name, const char *functions) {
  station_roster_t *r = NULL;
  for (int i = 0; i < st->nroster; i++) if (st->roster[i].cab == cab) r = &st->roster[i];
  if (!r) {
    if (st->nroster >= STATION_MAX_ROSTER) return false;
    r = &st->roster[st->nroster++];
  }
  r->cab = cab;
  snprintf(r->name, sizeof r->name, "%s", name);
  snprintf(r->functions, sizeof r->functions, "%s", functions);
  return true;
}

void station_init(station_t *st, scheduler_t *s, const station_io_t *io, const char *board) {
  memset(st, 0, sizeof *st);
  st->sched = s;
  st->io = *io;
  snprintf(st->board, sizeof st->board, "%s", board);
  tracks_init(&st->tracks);
  prog_init(&st->prog, 60);        // S-9.2.3: an ACK is at least 60 mA over the baseline
  st->prog_track = -1;
  for (size_t i = 0; i < sizeof default_roster / sizeof default_roster[0]; i++)
    set_roster(st, default_roster[i].cab, default_roster[i].name, default_roster[i].functions);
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

// main_on / prog_on, as clients understand them, from the outputs.
static void sum_power(station_t *st) {
  st->main_on = st->prog_on = false;
  for (int i = 0; i < TRACKS; i++) {
    const track_t *t = &st->tracks.t[i];
    if (!t->on) continue;
    if (track_is_main_like(t->mode)) st->main_on = true;
    if (t->mode == TRACK_PROG) st->prog_on = true;
  }
}

static void broadcast_power(station_t *st) {
  char out[160];
  sum_power(st);
  int n = 0;
  for (int i = 0; i < TRACKS; i++) n += snprintf(out + n, sizeof out - n, "<p%d %c>\n", st->tracks.t[i].on, track_letter(i));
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

// <1>, <1 MAIN>, <1 PROG>, <1 JOIN>, <1 A> (and <0 ...>). Returns false if the argument is unknown.
static bool set_power(station_t *st, bool on, const char *arg) {
  tracks_t *ts = &st->tracks;
  int k = arg ? track_index(arg) : -1;
  if (!arg) {
    for (int i = 0; i < TRACKS; i++) ts->t[i].on = on && ts->t[i].mode != TRACK_NONE;
    st->joined = false;
  } else if (!strcmp(arg, "MAIN")) {
    for (int i = 0; i < TRACKS; i++) if (track_is_main_like(ts->t[i].mode)) ts->t[i].on = on;
    st->joined = st->joined && on;
  } else if (!strcmp(arg, "PROG")) {
    for (int i = 0; i < TRACKS; i++) if (ts->t[i].mode == TRACK_PROG) ts->t[i].on = on;
    st->joined = false;
  } else if (!strcmp(arg, "JOIN") && on) {
    for (int i = 0; i < TRACKS; i++) if (ts->t[i].mode != TRACK_NONE) ts->t[i].on = true;
    st->joined = true;
  } else if (k >= 0) {
    ts->t[k].on = on && ts->t[k].mode != TRACK_NONE;
    if (!on && ts->t[k].mode == TRACK_PROG) st->joined = false;
  } else return false;
  return true;
}

static void turnout_states(station_t *st, int c) {
  char line[24];
  for (int i = 0; i < st->nturnouts; i++) {
    snprintf(line, sizeof line, "<H %d %d>\n", (int)st->turnouts[i].id, st->turnouts[i].thrown);
    reply(st, c, line);
  }
}

static station_turnout_t *turnout(station_t *st, int id) {
  for (int i = 0; i < st->nturnouts; i++) if (st->turnouts[i].id == (int32_t)id) return &st->turnouts[i];
  return NULL;
}

// Split "t 3 40 1" into words. Returns count.
static int words(char *s, char *w[], int max) {
  int n = 0;
  while (*s && n < max) {
    while (*s && isspace((unsigned char)*s)) s++;
    if (!*s) break;
    w[n++] = s;
    if (*s == '"') {                               // "a quoted string" is one word, quotes kept
      char *e = strchr(s + 1, '"');
      s = e ? e + 1 : s + strlen(s);
    } else {
      while (*s && !isspace((unsigned char)*s)) s++;
    }
    if (*s) *s++ = 0;
  }
  return n;
}

static bool num(const char *s, long *v) {
  char *end;
  *v = strtol(s, &end, 10);
  return s[0] && *end == 0;
}

// "text" -> text (into out). False if w isn't a complete quoted string.
static bool unquote(const char *w, char *out, size_t n) {
  size_t len = strlen(w);
  if (len < 2 || w[0] != '"' || w[len - 1] != '"') return false;
  snprintf(out, n, "%.*s", (int)(len - 2), w + 1);
  return true;
}

static void mark_save(station_t *st, uint8_t what, bool now) {
  st->save_mask |= what;
  st->save_seq++;
  if (now) st->save_now = true;
}

static void turnout_changed(station_t *st, int id, bool deleted) {
  if (st->io.turnout_changed) st->io.turnout_changed(st->io.ctx, id, deleted);
}

// <T id X>: DCC-EX's examine replies.
static void turnout_examine(station_t *st, int c, const station_turnout_t *t) {
  char out[96];
  switch (t->type) {
    case TURNOUT_SERVO:
      snprintf(out, sizeof out, "<H %d SERVO %u %u %u %u %d>\n", (int)t->id, t->vpin, t->thrown_pos, t->closed_pos,
               t->profile, t->thrown);
      break;
    case TURNOUT_VPIN:
      snprintf(out, sizeof out, "<H %d VPIN %u %d>\n", (int)t->id, t->vpin, t->thrown);
      break;
    default:
      snprintf(out, sizeof out, "<H %d DCC %u %u %d>\n<H %d %u %u %d>\n", (int)t->id, t->addr, t->sub, t->thrown,
               (int)t->id, t->addr, t->sub, t->thrown);
  }
  reply(st, c, out);
}

// <T ...> with two or more words: define a turnout (DCC-EX forms, plus an optional quoted
// description at the end). Returns false for <X>.
static bool turnout_define(station_t *st, char *a[], int na) {
  char desc[40] = "";
  bool have_desc = na > 1 && unquote(a[na - 1], desc, sizeof desc);
  if (have_desc) na--;
  long v[6] = {0};
  if (!num(a[0], &v[0]) || v[0] < 0 || v[0] > 32767) return false;
  station_turnout_t n;
  memset(&n, 0, sizeof n);
  n.id = (int32_t)v[0];
  const char *kind = a[1];
  bool dcc = !strcmp(kind, "DCC"), servo = !strcmp(kind, "SERVO"), vpin = !strcmp(kind, "VPIN");
  int first = (dcc || servo || vpin) ? 2 : 1;      // first number after the keyword
  if (na - first > 4) return false;
  for (int i = first; i < na; i++) if (!num(a[i], &v[i - first + 1])) return false;
  int nv = na - first;                             // how many numbers
  if (dcc && nv == 1) {                            // <T id DCC linear>: 1 -> 1/0 (as DCC-EX)
    if (v[1] < 1 || v[1] > 2044) return false;
    n.type = TURNOUT_DCC; n.addr = (uint16_t)((v[1] - 1) / 4 + 1); n.sub = (uint8_t)((v[1] - 1) % 4);
  } else if ((dcc && nv == 2) || (first == 1 && nv == 2)) {   // <T id DCC addr sub>, old <T id addr sub>
    if (v[1] < 0 || v[1] > 511 || v[2] < 0 || v[2] > 3) return false;
    n.type = TURNOUT_DCC; n.addr = (uint16_t)v[1]; n.sub = (uint8_t)v[2];
  } else if ((servo && (nv == 3 || nv == 4)) || (first == 1 && nv == 3)) {
    // <T id SERVO vpin thrown closed [profile]>, old <T id vpin thrown closed> (DCC-EX's order: thrown
    // first, as in DCCEXParser.cpp parseT and ServoTurnout::create; profile optional here, default 1)
    if (v[1] < 1 || v[1] > 32767 || v[2] < 0 || v[2] > 4095 || v[3] < 0 || v[3] > 4095) return false;
    long prof = nv == 4 ? v[4] : 1;
    if (prof < 0 || prof > 4) return false;
    n.type = TURNOUT_SERVO; n.vpin = (uint16_t)v[1]; n.thrown_pos = (uint16_t)v[2]; n.closed_pos = (uint16_t)v[3];
    n.profile = (uint8_t)prof;
  } else if (vpin && nv == 1) {                    // <T id VPIN vpin>
    if (v[1] < 1 || v[1] > 32767) return false;
    n.type = TURNOUT_VPIN; n.vpin = (uint16_t)v[1];
  } else return false;
  station_turnout_t *t = turnout(st, (int)n.id);
  if (t) {                                         // redefine: keep its state, and its name unless given
    n.thrown = t->thrown;
    snprintf(n.desc, sizeof n.desc, "%s", have_desc ? desc : t->desc);
    *t = n;
  } else {
    if (st->nturnouts >= STATION_MAX_TURNOUTS) return false;
    snprintf(n.desc, sizeof n.desc, "%s", desc);
    st->turnouts[st->nturnouts++] = n;
  }
  turnout_changed(st, (int)n.id, false);
  return true;
}

static bool turnout_delete(station_t *st, int id) {
  for (int i = 0; i < st->nturnouts; i++) {
    if (st->turnouts[i].id != id) continue;
    memmove(&st->turnouts[i], &st->turnouts[i + 1], (size_t)(st->nturnouts - i - 1) * sizeof st->turnouts[0]);
    st->nturnouts--;
    turnout_changed(st, id, true);
    return true;
  }
  return false;
}

// DCC accessory: coil on three times, then off once (as DCC-EX). on/off: 2 = both. The 'on'
// copies go as a burst: queued repeats are otherwise interleaved, and the 'off' would go out
// between them (on, off, on, on), leaving the coil on.
static void accessory(station_t *st, int addr, int sub, int output, int onoff) {
  dcc_packet_t p;
  if (onoff != 0 && dcc_accessory(&p, (uint16_t)addr, (uint8_t)sub, (uint8_t)output, true)) sched_queue_burst(st->sched, &p, 3);
  if (onoff != 1 && dcc_accessory(&p, (uint16_t)addr, (uint8_t)sub, (uint8_t)output, false)) sched_queue(st->sched, &p, 1);
}


// ---- programming track (phase 4b) -------------------------------------------------------
// Replies follow the DCC-EX 5 command summary:
//   <R>                -> <r addr>            <R cv>             -> <v cv value>
//   <R cv n s>         -> <r n|s|cv value>    <W addr>           -> <w addr>
//   <W cv value>       -> <r cv value>        <W cv value n s>   -> <r n|s|cv value>
//   <V cv value>       -> <v cv value>        <V cv bit value>   -> <v cv bit value>
//   <B cv bit value>   -> <r 0|0|cv bit value> (DCC++'s form)    <B cv bit value n s> -> <r n|s|cv bit value>
// -1 in place of the value when it fails (no PROG output, JOINed, no ACK, overload).
static void prog_reply(station_t *st, int c, prog_op_t op, int result) {
  char out[80];
  prog_t *p = &st->prog;
  switch (op) {
    case PROG_READ_ADDR: snprintf(out, sizeof out, "<r %d>\n", result); break;
    case PROG_WRITE_ADDR: snprintf(out, sizeof out, "<w %d>\n", result); break;
    case PROG_VERIFY_CV: snprintf(out, sizeof out, "<v %u %d>\n", p->cv, result); break;
    case PROG_VERIFY_BIT: snprintf(out, sizeof out, "<v %u %u %d>\n", p->cv, p->bit, result); break;
    case PROG_READ_CV:
    case PROG_WRITE_CV:
      if (st->prog_cb) snprintf(out, sizeof out, "<r %d|%d|%u %d>\n", st->prog_cb_num, st->prog_cb_sub, p->cv, result);
      else if (op == PROG_READ_CV) snprintf(out, sizeof out, "<v %u %d>\n", p->cv, result);
      else snprintf(out, sizeof out, "<r %u %d>\n", p->cv, result);
      break;
    case PROG_WRITE_BIT:
      snprintf(out, sizeof out, "<r %d|%d|%u %u %d>\n", st->prog_cb ? st->prog_cb_num : 0, st->prog_cb ? st->prog_cb_sub : 0,
               p->cv, p->bit, result);
      break;
    default: snprintf(out, sizeof out, "<X>\n");
  }
  reply(st, c, out);
}

static int prog_output(station_t *st) {
  for (int i = 0; i < TRACKS; i++) if (st->tracks.t[i].mode == TRACK_PROG) return i;
  return -1;
}

// Start a programming operation for client c, or answer -1 / <X> at once.
static void prog_begin(station_t *st, int c, prog_op_t op, long cv, long bit, long value, bool cb, long cbn, long cbs) {
  prog_t *p = &st->prog;
  if (prog_busy(p)) { reply(st, c, "<X>\n"); return; }
  bool range = op == PROG_READ_ADDR || (op == PROG_WRITE_ADDR ? cv >= 1 && cv <= 10239 : cv >= 1 && cv <= 1024);
  if (op == PROG_VERIFY_BIT || op == PROG_WRITE_BIT) range = range && bit >= 0 && bit <= 7 && (value == 0 || value == 1);
  if (op == PROG_VERIFY_CV || op == PROG_WRITE_CV) range = range && value >= 0 && value <= 255;
  if (!range) { reply(st, c, "<X>\n"); return; }
  // for the reply, even when it fails at once
  p->cv = (uint16_t)cv; p->bit = (uint8_t)bit;
  st->prog_cb = cb; st->prog_cb_num = (int)cbn; st->prog_cb_sub = (int)cbs;
  int k = prog_output(st);
  if (k < 0 || st->joined || st->tracks.t[k].tripped) { prog_reply(st, c, op, -1); return; }
  track_t *t = &st->tracks.t[k];
  bool fresh = !t->on;
  if (!prog_start(p, op, (uint16_t)cv, (uint8_t)bit, (uint8_t)value, fresh, st->now)) { prog_reply(st, c, op, -1); return; }
  st->prog_client = c;
  st->prog_track = k;
  st->prog_auto_off = fresh;
  t->on = true;                                   // powered for the operation (the hardware follows within 1 ms)
}

void station_poll(station_t *st, uint32_t now_ms) {
  st->now = now_ms;
  prog_t *p = &st->prog;
  if (!prog_busy(p)) return;
  int k = st->prog_track;
  const track_t *t = k >= 0 ? &st->tracks.t[k] : NULL;
  if (!t || t->mode != TRACK_PROG || !t->on || t->tripped || st->joined) prog_abort(p);
  if (prog_poll(p, now_ms) != PROG_DONE) return;
  if (st->prog_auto_off && k >= 0 && st->tracks.t[k].mode == TRACK_PROG) st->tracks.t[k].on = false;
  st->prog_auto_off = false;
  prog_reply(st, st->prog_client, p->done_op, p->result);
}

static void prog_diag(station_t *st, int c) {
  char out[200];
  const prog_t *p = &st->prog;
  int k = prog_output(st);
  snprintf(out, sizeof out,
           "<* PROG %s on output %c: baseline %d mA, ACK at +%d mA or the ACK pin; last operation: longest ACK %d ms, "
           "peak +%d mA; %lu steps, %lu ACKs, %lu packets *>\n",
           prog_busy(p) ? "busy" : "idle", k >= 0 ? track_letter(k) : '-', prog_baseline(p), p->ack_ma, p->last_run_ms,
           p->last_peak_ma, (unsigned long)p->steps, (unsigned long)p->acks, (unsigned long)p->packets);
  reply(st, c, out);
}

// ---- commands -------------------------------------------------------------------------
void station_command(station_t *st, int c, const char *body) {
  char buf[256], out[256];
  snprintf(buf, sizeof buf, "%s", body);
  char *w[10];
  int n = words(buf, w, 10);
  if (!n) return;
  // The opcode is the first character; anything after it in the same word is the first argument
  // (<s>, <JT>, <1 MAIN>, <t 3 40 1>, <F3 0 1> all work).
  char op = w[0][0];
  char *a[10]; int na = 0;
  if (w[0][1]) a[na++] = w[0] + 1;
  for (int i = 1; i < n && na < 10; i++) a[na++] = w[i];
  long v[4];

  switch (op) {
    case 's':
      snprintf(out, sizeof out, "<iDCC-EX V-%s / %s / esp-dcc-station G-%s>\n", PROTOCOL_VERSION, st->board, STATION_VERSION);
      reply(st, c, out);
      broadcast_power(st);
      turnout_states(st, c);
      return;

    case '1': case '0':
      if (!set_power(st, op == '1', na ? a[0] : NULL)) { reply(st, c, "<X>\n"); return; }
      broadcast_power(st);
      return;

    case '=': {                                    // <=> list outputs, <= A MAIN>, <= B DC 2>
      if (na == 0) {
        for (int i = 0; i < TRACKS; i++) { track_line(&st->tracks, i, out, sizeof out); reply(st, c, out); }
        return;
      }
      int k = track_index(a[0]);
      track_mode_t m; uint16_t cab;
      if (k < 0 || na < 2 || na > 3 || !track_parse(a[1], na == 3 ? a[2] : NULL, &m, &cab)) { reply(st, c, "<X>\n"); return; }
      track_t *t = &st->tracks.t[k];
      if (t->mode != m || t->cab != cab) {
        bool was_on = t->on;
        t->on = false;                             // a change of mode always turns the output off first
        t->tripped = false;
        if (t->mode == TRACK_PROG || m == TRACK_PROG) st->joined = false;
        t->mode = m;
        t->cab = cab;
        if (st->io.tracks_changed) st->io.tracks_changed(st->io.ctx);
        track_line(&st->tracks, k, out, sizeof out);
        bcast(st, out);
        if (was_on) broadcast_power(st);
      } else {
        track_line(&st->tracks, k, out, sizeof out);
        reply(st, c, out);
      }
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
      if (na == 0) {
        if (st->nturnouts == 0) reply(st, c, "<X>\n");
        else turnout_states(st, c);
        return;
      }
      if (!num(a[0], &v[0])) { reply(st, c, "<X>\n"); return; }
      station_turnout_t *t = turnout(st, (int)v[0]);
      if (na == 1) {                               // <T id>: delete
        reply(st, c, turnout_delete(st, (int)v[0]) ? "<O>\n" : "<X>\n");
        return;
      }
      if (na == 2 && t) {
        if (!strcmp(a[1], "X")) { turnout_examine(st, c, t); return; }
        bool thrown;
        if (!strcmp(a[1], "1") || !strcmp(a[1], "T")) thrown = true;
        else if (!strcmp(a[1], "0") || !strcmp(a[1], "C")) thrown = false;
        else { reply(st, c, "<X>\n"); return; }
        if (t->thrown != thrown && st->turnouts_stored) mark_save(st, STATION_SAVE_STATES, false);
        t->thrown = thrown;
        if (t->type == TURNOUT_DCC) accessory(st, t->addr, t->sub, thrown, 2);
        snprintf(out, sizeof out, "<H %d %d>\n", (int)t->id, t->thrown);
        bcast(st, out);
        return;
      }
      reply(st, c, na >= 3 && turnout_define(st, a, na) ? "<O>\n" : "<X>\n");
      return;
    }

    case 'a': {                                    // <a addr sub 0|1 [onoff]>, <a linear 0|1>: no reply
      long p[4];
      if (na < 2 || na > 4) { reply(st, c, "<X>\n"); return; }
      for (int i = 0; i < na; i++) if (!num(a[i], &p[i])) { reply(st, c, "<X>\n"); return; }
      long addr, sub, act, onoff = 2;
      if (na == 2) {
        if (p[0] < 1 || p[0] > 2044) { reply(st, c, "<X>\n"); return; }
        addr = (p[0] - 1) / 4 + 1; sub = (p[0] - 1) % 4; act = p[1];
      } else {
        addr = p[0]; sub = p[1]; act = p[2];
        if (na == 4) onoff = p[3];
      }
      if (addr < 0 || addr > 511 || sub < 0 || sub > 3 || act < 0 || act > 1 || onoff < 0 || onoff > 2) {
        reply(st, c, "<X>\n");
        return;
      }
      accessory(st, (int)addr, (int)sub, (int)act, (int)onoff);
      return;
    }

    case 'E':                                      // save definitions, as DCC-EX: <e turnouts sensors outputs>
      if (na) { reply(st, c, "<X>\n"); return; }
      st->turnouts_stored = true;
      mark_save(st, STATION_SAVE_TURNOUTS | STATION_SAVE_STATES | STATION_SAVE_ROSTER, true);
      snprintf(out, sizeof out, "<e %d 0 0>\n", st->nturnouts);
      reply(st, c, out);
      return;

    case 'e':                                      // erase the saved definitions (the ones in use stay)
      if (na) { reply(st, c, "<X>\n"); return; }
      st->turnouts_stored = false;
      st->save_mask &= (uint8_t)~(STATION_SAVE_TURNOUTS | STATION_SAVE_STATES);
      mark_save(st, STATION_ERASE, true);
      reply(st, c, "<O>\n");
      return;

    case 'J': {
      if (na == 0) { reply(st, c, "<X>\n"); return; }
      char what = a[0][0];
      if (what == 'T') {
        if (na == 1) {
          int m = snprintf(out, sizeof out, "<jT");
          for (int i = 0; i < st->nturnouts && m < (int)sizeof out - 8; i++) m += snprintf(out + m, sizeof out - m, " %d", (int)st->turnouts[i].id);
          snprintf(out + m, sizeof out - m, ">\n");
        } else if (num(a[1], &v[0])) {
          station_turnout_t *t = turnout(st, (int)v[0]);
          if (t) snprintf(out, sizeof out, "<jT %d %c \"%s\">\n", (int)t->id, t->thrown ? 'T' : 'C', t->desc);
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
      if (what == 'I' || what == 'G') {             // current per output, mA; limits per output
        int m = snprintf(out, sizeof out, "<j%c", what);
        for (int i = 0; i < TRACKS; i++) {
          const track_t *t = &st->tracks.t[i];
          int v = what == 'G' ? track_limit(&st->tracks, i) : (t->tripped ? -1 : t->ma);
          m += snprintf(out + m, sizeof out - m, " %d", v);
        }
        snprintf(out + m, sizeof out - m, ">\n");
        reply(st, c, out);
        return;
      }
      reply(st, c, "<X>\n");
      return;
    }

    case 'c':
      snprintf(out, sizeof out, "<c CurrentMAIN %d C Milli 0 %d 1 %d>\n", st->tracks.t[0].ma,
               track_limit(&st->tracks, 0), track_limit(&st->tracks, 0));
      reply(st, c, out);
      return;

    case '#':
      snprintf(out, sizeof out, "<# %d>\n", SCHED_MAX_LOCOS);
      reply(st, c, out);
      return;

    case 'w':                                      // <w cab cv value>: POM write byte, on the main
    case 'b': {                                    // <b cab cv bit value>: POM write bit
      long pv[4];
      int need = op == 'w' ? 3 : 4;
      if (na != need) { reply(st, c, "<X>\n"); return; }
      for (int i = 0; i < na; i++) if (!num(a[i], &pv[i])) { reply(st, c, "<X>\n"); return; }
      dcc_packet_t k;
      bool ok = pv[0] >= 1 && pv[0] <= 10239 && pv[1] >= 1 && pv[1] <= 1024 &&
                (op == 'w' ? (pv[2] >= 0 && pv[2] <= 255 && dcc_pom_write_byte(&k, (uint16_t)pv[0], (uint16_t)pv[1], (uint8_t)pv[2]))
                            : (pv[2] >= 0 && pv[2] <= 7 && (pv[3] == 0 || pv[3] == 1) &&
                               dcc_pom_write_bit(&k, (uint16_t)pv[0], (uint16_t)pv[1], (uint8_t)pv[2], (uint8_t)pv[3])));
      if (!ok || !sched_queue_burst(st->sched, &k, 4)) { reply(st, c, "<X>\n"); return; }
      return;                                      // DCC-EX sends no reply: the main can't answer without RailCom
    }

    case 'R': {                                    // <R>, <R cv>, <R cv n s>
      for (int i = 0; i < na && i < 4; i++) if (!num(a[i], &v[i])) { reply(st, c, "<X>\n"); return; }
      if (na == 0) prog_begin(st, c, PROG_READ_ADDR, 0, 0, 0, false, 0, 0);
      else if (na == 1) prog_begin(st, c, PROG_READ_CV, v[0], 0, 0, false, 0, 0);
      else if (na == 3) prog_begin(st, c, PROG_READ_CV, v[0], 0, 0, true, v[1], v[2]);
      else reply(st, c, "<X>\n");
      return;
    }

    case 'W': {                                    // <W addr>, <W cv value>, <W cv value n s>
      for (int i = 0; i < na && i < 4; i++) if (!num(a[i], &v[i])) { reply(st, c, "<X>\n"); return; }
      if (na == 1) prog_begin(st, c, PROG_WRITE_ADDR, v[0], 0, 0, false, 0, 0);
      else if (na == 2) prog_begin(st, c, PROG_WRITE_CV, v[0], 0, v[1], false, 0, 0);
      else if (na == 4) prog_begin(st, c, PROG_WRITE_CV, v[0], 0, v[1], true, v[2], v[3]);
      else reply(st, c, "<X>\n");
      return;
    }

    case 'V': {                                    // <V cv value>, <V cv bit value>
      for (int i = 0; i < na && i < 3; i++) if (!num(a[i], &v[i])) { reply(st, c, "<X>\n"); return; }
      if (na == 2) prog_begin(st, c, PROG_VERIFY_CV, v[0], 0, v[1], false, 0, 0);
      else if (na == 3) prog_begin(st, c, PROG_VERIFY_BIT, v[0], v[1], v[2], false, 0, 0);
      else reply(st, c, "<X>\n");
      return;
    }

    case 'B': {                                    // <B cv bit value>, <B cv bit value n s>
      long w[5];
      for (int i = 0; i < na && i < 5; i++) if (!num(a[i], &w[i])) { reply(st, c, "<X>\n"); return; }
      if (na == 3) prog_begin(st, c, PROG_WRITE_BIT, w[0], w[1], w[2], false, 0, 0);
      else if (na == 5) prog_begin(st, c, PROG_WRITE_BIT, w[0], w[1], w[2], true, w[3], w[4]);
      else reply(st, c, "<X>\n");
      return;
    }

    case 'D': {
      const char *args = body + 1;
      while (*args == ' ') args++;
      if (!strcmp(args, "PROG")) { prog_diag(st, c); return; }
      if (!strncmp(args, "ACK LIMIT ", 10)) {      // <D ACK LIMIT mA>, as in DCC-EX
        long lim;
        if (num(args + 10, &lim) && lim >= 0 && lim <= 1000) { st->prog.ack_ma = (int)lim; prog_diag(st, c); return; }
        reply(st, c, "<X>\n");
        return;
      }
      if (na && !strcmp(a[0], "ROSTER")) {               // <D ROSTER cab "name" "functions">, <D ROSTER cab> (delete)
        long cab;
        char name[32], fns[120];
        if (na == 2 && num(a[1], &cab)) {
          for (int i = 0; i < st->nroster; i++) {
            if (st->roster[i].cab != cab) continue;
            memmove(&st->roster[i], &st->roster[i + 1], (size_t)(st->nroster - i - 1) * sizeof st->roster[0]);
            st->nroster--;
            reply(st, c, "<O>\n");
            return;
          }
        } else if ((na == 3 || na == 4) && num(a[1], &cab) && cab >= 1 && cab <= 10239 && unquote(a[2], name, sizeof name) &&
                   strlen(a[2]) - 2 < sizeof name && (na == 3 ? (fns[0] = 0, true) : unquote(a[3], fns, sizeof fns)) &&
                   (na == 3 || strlen(a[3]) - 2 < sizeof fns) && set_roster(st, (uint16_t)cab, name, fns)) {
          reply(st, c, "<O>\n");
          return;
        }
        reply(st, c, "<X>\n");
        return;
      }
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

// ---- storage (phase 5) ----------------------------------------------------------------------
uint8_t station_take_save(station_t *st, uint32_t now_ms) {
  if (!st->save_mask) return 0;
  if (st->save_seq != st->save_seen_seq) { st->save_seen_seq = st->save_seq; st->save_changed_ms = now_ms; }
  if (!st->save_now && now_ms - st->save_changed_ms < 2000) return 0;
  uint8_t m = st->save_mask;
  st->save_mask = 0;
  st->save_now = false;
  return m;
}

// A blob is a 4-byte header (magic, version, record size, count) then the records. Same
// firmware writes and reads it, so records are the structs as they are in memory; a change
// to a struct changes its size, and an old blob is then ignored rather than misread.
#define BLOB_TURNOUTS 'T'
#define BLOB_STATES   'S'
#define BLOB_ROSTER   'R'
#define BLOB_VERSION  1
typedef struct { int32_t id; uint8_t thrown; } saved_state_t;

static size_t pack(uint8_t magic, const void *recs, size_t size, int count, uint8_t *buf, size_t n) {
  size_t len = 4 + size * (size_t)count;
  if (len > n || size > 255 || count > 255) return 0;
  buf[0] = magic; buf[1] = BLOB_VERSION; buf[2] = (uint8_t)size; buf[3] = (uint8_t)count;
  memcpy(buf + 4, recs, size * (size_t)count);
  return len;
}

// Checks the header; returns the record count, or -1.
static int unpack(uint8_t magic, size_t size, int max, const uint8_t *buf, size_t len) {
  if (!buf || len < 4 || buf[0] != magic || buf[1] != BLOB_VERSION || buf[2] != size) return -1;
  int count = buf[3];
  if (count > max || len != 4 + size * (size_t)count) return -1;
  return count;
}

size_t station_pack_turnouts(const station_t *st, uint8_t *buf, size_t n) {
  return pack(BLOB_TURNOUTS, st->turnouts, sizeof st->turnouts[0], st->nturnouts, buf, n);
}

bool station_load_turnouts(station_t *st, const uint8_t *buf, size_t len) {
  int count = unpack(BLOB_TURNOUTS, sizeof st->turnouts[0], STATION_MAX_TURNOUTS, buf, len);
  if (count < 0) return false;
  memcpy(st->turnouts, buf + 4, sizeof st->turnouts[0] * (size_t)count);
  st->nturnouts = count;
  for (int i = 0; i < count; i++) st->turnouts[i].desc[sizeof st->turnouts[i].desc - 1] = 0;
  st->turnouts_stored = true;
  return true;
}

size_t station_pack_states(const station_t *st, uint8_t *buf, size_t n) {
  saved_state_t s[STATION_MAX_TURNOUTS];
  for (int i = 0; i < st->nturnouts; i++) { s[i].id = st->turnouts[i].id; s[i].thrown = st->turnouts[i].thrown; }
  return pack(BLOB_STATES, s, sizeof s[0], st->nturnouts, buf, n);
}

bool station_load_states(station_t *st, const uint8_t *buf, size_t len) {
  int count = unpack(BLOB_STATES, sizeof(saved_state_t), STATION_MAX_TURNOUTS, buf, len);
  if (count < 0) return false;
  for (int i = 0; i < count; i++) {
    saved_state_t s;
    memcpy(&s, buf + 4 + i * sizeof s, sizeof s);
    station_turnout_t *t = turnout(st, (int)s.id);
    if (t) t->thrown = s.thrown != 0;
  }
  return true;
}

size_t station_pack_roster(const station_t *st, uint8_t *buf, size_t n) {
  return pack(BLOB_ROSTER, st->roster, sizeof st->roster[0], st->nroster, buf, n);
}

bool station_load_roster(station_t *st, const uint8_t *buf, size_t len) {
  int count = unpack(BLOB_ROSTER, sizeof st->roster[0], STATION_MAX_ROSTER, buf, len);
  if (count < 0) return false;
  memcpy(st->roster, buf + 4, sizeof st->roster[0] * (size_t)count);
  st->nroster = count;
  for (int i = 0; i < count; i++) {
    st->roster[i].name[sizeof st->roster[i].name - 1] = 0;
    st->roster[i].functions[sizeof st->roster[i].functions - 1] = 0;
  }
  return true;
}
