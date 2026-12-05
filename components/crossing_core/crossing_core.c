// crossing_core.c: see crossing_core.h.
#include "crossing_core.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>

static const char *const sname[] = {"A", "I", "B"};

static void logf_(crossing_t *cx, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void logf_(crossing_t *cx, const char *fmt, ...) {
  if (!cx->log) return;
  char line[112];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(line, sizeof line, fmt, ap);
  va_end(ap);
  cx->log(cx->ctx, line);
}

void cx_default_config(cx_config_t *c) {
  memset(c, 0, sizeof *c);
  c->clear_ms = 2000;
  c->gate_delay_ms = 3000;
  c->lower_ms = 4000;
  c->raise_ms = 6000;
  c->release_ms = 60000;
  c->flashes_per_min = 45;
  c->bell_period_ms = 300;
  c->bell_strike_ms = 60;
  c->failsafe_ms = 30000;
  c->stuck_ms = 600000;
  c->gate_off_ms = 500;
  c->gate_up = 205;
  c->gate_down = 410;
}

void cx_init(crossing_t *cx, const cx_config_t *cfg, cx_log_fn log, void *ctx) {
  memset(cx, 0, sizeof *cx);
  cx->cfg = *cfg;
  if (cx->cfg.flashes_per_min < 35) cx->cfg.flashes_per_min = 35;   // the legal range
  if (cx->cfg.flashes_per_min > 65) cx->cfg.flashes_per_min = 65;
  if (cx->cfg.gate_delay_ms < 3000) cx->cfg.gate_delay_ms = 3000;
  if (!cx->cfg.lower_ms) cx->cfg.lower_ms = 1;
  if (!cx->cfg.raise_ms) cx->cfg.raise_ms = 1;
  cx->entry = -1;
  cx->log = log;
  cx->ctx = ctx;
  cx->out.gate = cx->cfg.gate_up;          // at start: put the gate up (the arm's position is unknown)
}

const char *cx_state_name(cx_state_t s) {
  static const char *const n[] = {"idle", "flashing", "lowering", "down", "raising"};
  return (unsigned)s < 5 ? n[s] : "?";
}

const char *cx_mode_name(cx_mode_t m) {
  return m == CX_ON ? "on" : m == CX_OFF ? "off" : "auto";
}

bool cx_parse_mode(const char *s, cx_mode_t *m) {
  if (!strcasecmp(s, "AUTO")) *m = CX_AUTO;
  else if (!strcasecmp(s, "ON")) *m = CX_ON;
  else if (!strcasecmp(s, "OFF")) *m = CX_OFF;
  else return false;
  return true;
}

int cx_parse_sensor(const char *p) {
  if (!strcmp(p, "1")) return 1;
  if (!strcmp(p, "0")) return 0;
  const char *k = strstr(p, "\"covered\"");
  if (!k) return -1;
  k += 9;
  while (*k == ' ') k++;
  if (*k++ != ':') return -1;
  while (*k == ' ') k++;
  if (!strncmp(k, "true", 4)) return 1;
  if (!strncmp(k, "false", 5)) return 0;
  return -1;
}

void cx_sensor(crossing_t *cx, int which, bool covered) {
  if (which < 0 || which > 2) return;
  cx->raw[which] = covered;
}

void cx_link(crossing_t *cx, bool up) {
  if (up && !cx->link_up) cx->link_down_ms = 0;
  cx->link_up = up;
}

void cx_set_mode(crossing_t *cx, cx_mode_t m) {
  if (m != cx->mode) logf_(cx, "mode %s", cx_mode_name(m));
  cx->mode = m;
}

static void start_det(crossing_t *cx, int entry) {
  cx->det = true;
  cx->entry = entry;
  cx->det_ms = 0;
  cx->island_seen = entry == CX_I;
  for (int i = 0; i < 3; i++) cx->lockout[i] = false;
  if (entry == CX_A || entry == CX_B) {        // the far approach will see this train leave
    int far = entry == CX_A ? CX_B : CX_A;
    cx->lockout[far] = true;
    cx->lock_seen[far] = cx->covered[far];
    cx->lock_ms[far] = 0;
  } else {                                     // started on the road: direction unknown
    cx->lockout[CX_A] = cx->lockout[CX_B] = true;
    cx->lock_seen[CX_A] = cx->covered[CX_A];
    cx->lock_seen[CX_B] = cx->covered[CX_B];
    cx->lock_ms[CX_A] = cx->lock_ms[CX_B] = 0;
  }
  logf_(cx, "train detected at %s", sname[entry]);
}

static void sensors(crossing_t *cx, unsigned ms) {
  bool was[3];
  for (int i = 0; i < 3; i++) {
    was[i] = cx->covered[i];
    if (cx->raw[i]) {
      cx->covered[i] = true;
      cx->clear_for[i] = 0;
      cx->covered_for[i] += ms;
      if (cx->cfg.stuck_ms && cx->covered_for[i] >= cx->cfg.stuck_ms && !cx->stuck_reported[i]) {
        cx->stuck_reported[i] = true;
        logf_(cx, "sensor %s covered for %u min: dirt on it, or a car parked over it?", sname[i],
              cx->cfg.stuck_ms / 60000);
      }
    } else {
      cx->covered_for[i] = 0;
      cx->stuck_reported[i] = false;
      cx->clear_for[i] += ms;
      if (cx->clear_for[i] >= cx->cfg.clear_ms) cx->covered[i] = false;
    }
  }
  // Far-approach lockouts: end when the departing train has passed it (covered, then clear),
  // or when nothing reached it within release_ms after the detection ended.
  for (int i = 0; i < 3; i += 2) {
    if (!cx->lockout[i]) continue;
    if (cx->covered[i]) cx->lock_seen[i] = true;
    else if (cx->lock_seen[i]) cx->lockout[i] = false;
    if (!cx->det) {
      cx->lock_ms[i] += ms;
      if (!cx->lock_seen[i] && cx->lock_ms[i] >= cx->cfg.release_ms) cx->lockout[i] = false;
    }
  }
  if (!cx->det) {
    if (cx->covered[CX_I] && !was[CX_I]) start_det(cx, CX_I);
    else if (cx->covered[CX_A] && !was[CX_A] && !cx->lockout[CX_A]) start_det(cx, CX_A);
    else if (cx->covered[CX_B] && !was[CX_B] && !cx->lockout[CX_B]) start_det(cx, CX_B);
    return;
  }
  cx->det_ms += ms;
  if (cx->covered[CX_I]) cx->island_seen = true;
  if (cx->island_seen && !cx->covered[CX_I]) {
    cx->det = false;
    for (int i = 0; i < 3; i += 2) cx->lock_ms[i] = 0;
    logf_(cx, "train off the road");
  } else if (!cx->island_seen && cx->det_ms >= cx->cfg.release_ms) {
    cx->det = false;
    cx->lockout[CX_A] = cx->lockout[CX_B] = false;   // that train never got here
    logf_(cx, "released: nothing reached the road in %u s", cx->cfg.release_ms / 1000);
  }
}

static void set_state(crossing_t *cx, cx_state_t s) {
  if (s == cx->state) return;
  if (cx->state == CX_IDLE) cx->flash_ms = 0;
  cx->state = s;
  cx->st_ms = 0;
  logf_(cx, "state %s", cx_state_name(s));
}

void cx_tick(crossing_t *cx, unsigned ms) {
  sensors(cx, ms);
  // Fail-safe: MQTT lost too long -> activate.
  if (!cx->link_up) {
    cx->link_down_ms += ms;
    if (cx->cfg.failsafe_ms && cx->link_down_ms >= cx->cfg.failsafe_ms && !cx->failsafe) {
      cx->failsafe = true;
      logf_(cx, "fail-safe: no MQTT for %u s, gates down", cx->cfg.failsafe_ms / 1000);
    }
  } else if (cx->failsafe) {
    cx->failsafe = false;
    logf_(cx, "MQTT back: fail-safe off");
  }
  bool demand = cx->mode == CX_ON || (cx->mode == CX_AUTO && (cx->det || cx->failsafe));

  cx->st_ms += ms;
  const int full = 1000000;
  switch (cx->state) {
    case CX_IDLE:
      if (demand) set_state(cx, CX_FLASHING);
      break;
    case CX_FLASHING:
      if (!demand) set_state(cx, cx->gate_p > 0 ? CX_RAISING : CX_IDLE);
      else if (cx->st_ms >= cx->cfg.gate_delay_ms) set_state(cx, CX_LOWERING);
      break;
    case CX_LOWERING:
      if (!demand) { set_state(cx, CX_RAISING); break; }
      cx->gate_p += (int)((long long)full * ms / cx->cfg.lower_ms);
      if (cx->gate_p >= full) { cx->gate_p = full; set_state(cx, CX_DOWN); }
      break;
    case CX_DOWN:
      if (!demand) set_state(cx, CX_RAISING);
      break;
    case CX_RAISING:
      if (demand) { set_state(cx, CX_LOWERING); break; }   // lamps never stopped: no new 3 s
      cx->gate_p -= (int)((long long)full * ms / cx->cfg.raise_ms);
      if (cx->gate_p <= 0) { cx->gate_p = 0; set_state(cx, CX_IDLE); cx->gate_idle_ms = 0; }
      break;
  }

  // Outputs.
  bool on = cx->state != CX_IDLE;
  if (on) cx->flash_ms += ms;
  unsigned period = 60000u / cx->cfg.flashes_per_min;      // one full L-then-R cycle
  unsigned ph = on ? cx->flash_ms % period : 0;
  cx->out.lamp_l = on && ph < period / 2;
  cx->out.lamp_r = on && ph >= period / 2;
  cx->out.tip = on;
  bool ring = on && !(cx->cfg.bell_quiet_when_down && cx->state == CX_DOWN);
  cx->out.bell = ring && (cx->flash_ms % cx->cfg.bell_period_ms) < cx->cfg.bell_strike_ms;
  int16_t pos = (int16_t)(cx->cfg.gate_up + (long long)(cx->cfg.gate_down - cx->cfg.gate_up) * cx->gate_p / full);
  if (on || !cx->cfg.gate_off_ms) cx->out.gate = pos;
  else {
    cx->gate_idle_ms += ms;
    cx->out.gate = cx->gate_idle_ms >= cx->cfg.gate_off_ms ? 0 : pos;
  }
}
