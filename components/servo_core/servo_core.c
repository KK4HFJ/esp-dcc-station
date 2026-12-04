// servo_core.c: see servo_core.h.
#include "servo_core.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>

static void logf_(servo_core_t *sc, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void logf_(servo_core_t *sc, const char *fmt, ...) {
  if (!sc->log) return;
  char line[112];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(line, sizeof line, fmt, ap);
  va_end(ap);
  sc->log(sc->ctx, line);
}

void sc_init(servo_core_t *sc, const char *prefix, uint16_t first_vpin, int nout, uint16_t off_after_ms,
             int16_t min_count, int16_t max_count, sc_output_fn out, sc_log_fn log, void *ctx) {
  memset(sc, 0, sizeof *sc);
  snprintf(sc->prefix, sizeof sc->prefix, "%s", prefix);
  sc->first_vpin = first_vpin;
  sc->nout = nout < 0 ? 0 : nout > SC_MAX_OUTPUTS ? SC_MAX_OUTPUTS : nout;
  sc->off_after_ms = off_after_ms;
  sc->min_count = min_count;
  sc->max_count = max_count;
  sc->out = out;
  sc->log = log;
  sc->ctx = ctx;
  for (int i = 0; i < SC_MAX_OUTPUTS; i++) { sc->m[i].pos = -1; sc->m[i].turnout = -1; }
}

int sc_topic(const char *prefix, const char *topic, int *kind) {
  size_t pl = strlen(prefix);
  if (strncmp(topic, prefix, pl) || strncmp(topic + pl, "/turnout/", 9)) return -1;
  const char *p = topic + pl + 9;
  if (*p < '0' || *p > '9') return -1;
  long id = 0;
  while (*p >= '0' && *p <= '9') {
    id = id * 10 + (*p++ - '0');
    if (id > 32767) return -1;
  }
  if (!*p) { *kind = 0; return (int)id; }
  if (!strcmp(p, "/servo")) { *kind = 1; return (int)id; }
  return -1;
}

static bool json_int(const char *json, const char *key, long *v) {
  char k[16];
  snprintf(k, sizeof k, "\"%s\"", key);
  const char *p = strstr(json, k);
  if (!p) return false;
  p += strlen(k);
  while (*p == ' ') p++;
  if (*p++ != ':') return false;
  while (*p == ' ') p++;
  char *end;
  *v = strtol(p, &end, 10);
  return end != p;
}

bool sc_parse_servo(const char *json, uint16_t *vpin, uint16_t *closed, uint16_t *thrown, uint8_t *profile) {
  long v, c, t, pr;
  if (!json_int(json, "vpin", &v) || !json_int(json, "closed", &c) || !json_int(json, "thrown", &t) ||
      !json_int(json, "profile", &pr))
    return false;
  if (v < 0 || v > 65535 || c < 0 || c > 4095 || t < 0 || t > 4095 || pr < 0 || pr > 255) return false;
  *vpin = (uint16_t)v; *closed = (uint16_t)c; *thrown = (uint16_t)t; *profile = (uint8_t)pr;
  return true;
}

unsigned sc_profile_ms(uint8_t profile) {
  switch (profile & 0x7f) {
    case 1: return 500;
    case 2: return 1000;
    case 3: return 2000;
    case 4: return 820;
    default: return 0;
  }
}

// Bounce: (time ms, share of the travel in thousandths). Our own curve: reach the target in 0.4 s,
// fall back 14 %, return, fall back 7 %, return, fall back 3 %, settle.
static const int16_t bounce[][2] = {{0, 0}, {400, 1000}, {480, 860}, {560, 1000}, {630, 930},
                                     {700, 1000}, {760, 970}, {820, 1000}};

static int share(const sc_motion_t *m) {        // thousandths of the travel done at m->t_ms
  if (m->dur_ms == 0 || m->t_ms >= m->dur_ms) return 1000;
  if ((m->profile & 0x7f) == 4) {
    for (size_t i = 1; i < sizeof bounce / sizeof bounce[0]; i++)
      if (m->t_ms <= bounce[i][0]) {
        int t0 = bounce[i - 1][0], s0 = bounce[i - 1][1], t1 = bounce[i][0], s1 = bounce[i][1];
        return s0 + (s1 - s0) * (m->t_ms - t0) / (t1 - t0);
      }
    return 1000;
  }
  return (int)(1000L * m->t_ms / m->dur_ms);
}

static int16_t clamp(const servo_core_t *sc, int v, int id) {
  if (v < sc->min_count || v > sc->max_count) {
    int c = v < sc->min_count ? sc->min_count : sc->max_count;
    logf_((servo_core_t *)sc, "turnout %d: position %d is outside %d..%d, using %d", id, v, sc->min_count,
          sc->max_count, c);
    return (int16_t)c;
  }
  return (int16_t)v;
}

static int out_index(const servo_core_t *sc, uint16_t vpin) {
  int i = (int)vpin - sc->first_vpin;
  return i >= 0 && i < sc->nout ? i : -1;
}

// Start (or redirect) the move for turnout t, from wherever the arm is now.
static void move(servo_core_t *sc, const sc_turnout_t *t) {
  int o = out_index(sc, t->vpin);
  if (o < 0 || !t->have_cfg || !t->state) return;
  sc_motion_t *m = &sc->m[o];
  int16_t to = clamp(sc, t->state == 'T' ? t->thrown : t->closed, t->id);
  m->profile = t->profile;
  m->turnout = t->id;
  if (m->pos < 0) {                            // position unknown: jump there
    m->from = to;
    m->dur_ms = 0;
  } else {
    if (m->pos == to && !m->moving) {          // already there: just make sure it holds
      m->to = to;
      if (!m->on) { m->hold_ms = 0; m->on = true; m->sent = -1; }
      return;
    }
    m->from = m->pos;
    unsigned full = sc_profile_ms(t->profile);
    int span = abs(t->thrown - t->closed);
    int d = abs(to - m->pos);
    // A partial move (reversed halfway, say) takes its share of the end-to-end time. Bounce
    // always plays its whole curve.
    m->dur_ms = (uint16_t)((t->profile & 0x7f) == 4 || span == 0 || d >= span ? full : full * (unsigned)d / (unsigned)span);
  }
  m->to = to;
  m->t_ms = 0;
  m->hold_ms = 0;
  m->moving = true;
  m->on = true;
  logf_(sc, "turnout %d %s: vpin %u output %d, %d -> %d (profile %u, %u ms)", t->id,
        t->state == 'T' ? "thrown" : "closed", t->vpin, o, m->from, to, t->profile, m->dur_ms);
}

static sc_turnout_t *find(servo_core_t *sc, int id, bool create) {
  for (int i = 0; i < sc->nt; i++) if (sc->t[i].id == id) return &sc->t[i];
  if (!create || sc->nt >= SC_MAX_TURNOUTS) return NULL;
  sc_turnout_t *t = &sc->t[sc->nt++];
  memset(t, 0, sizeof *t);
  t->id = id;
  return t;
}

// Stop output o unless another turnout (other than except) still drives it.
static bool release(servo_core_t *sc, int o, const sc_turnout_t *except) {
  if (o < 0) return false;
  for (int i = 0; i < sc->nt; i++)
    if (&sc->t[i] != except && sc->t[i].have_cfg && out_index(sc, sc->t[i].vpin) == o) return false;
  sc_motion_t *m = &sc->m[o];
  m->moving = false;
  m->on = false;
  m->pos = -1;
  if (m->sent) { m->sent = 0; if (sc->out) sc->out(sc->ctx, o, 0); }
  return true;
}

static void drop(servo_core_t *sc, sc_turnout_t *t) { *t = sc->t[--sc->nt]; }   // order doesn't matter

static void forget(servo_core_t *sc, sc_turnout_t *t) {
  int o = t->have_cfg ? out_index(sc, t->vpin) : -1;
  int id = t->id;
  drop(sc, t);
  if (release(sc, o, NULL)) logf_(sc, "turnout %d deleted: output %d off", id, o);
}

bool sc_message(servo_core_t *sc, const char *topic, const char *payload) {
  int kind;
  int id = sc_topic(sc->prefix, topic, &kind);
  if (id < 0) return false;
  sc_turnout_t *t = find(sc, id, payload[0] != 0);
  if (!t) return true;                         // a clear for a turnout we never had
  if (kind == 0) {                             // state
    if (!payload[0]) {                         // deleted (its /servo clear does the rest)
      t->state = 0;
      if (!t->have_cfg) forget(sc, t);
      return true;
    }
    char s = payload[0] == 'T' || payload[0] == '1' ? 'T' : payload[0] == 'C' || payload[0] == '0' ? 'C' : 0;
    if (!s) return true;
    t->state = s;
    move(sc, t);
    return true;
  }
  if (!payload[0]) { forget(sc, t); return true; }   // servo settings cleared: deleted
  uint16_t vpin, closed, thrown;
  uint8_t prof;
  if (!sc_parse_servo(payload, &vpin, &closed, &thrown, &prof)) {
    logf_(sc, "turnout %d: can't read its servo settings: %s", id, payload);
    return true;
  }
  int old_o = t->have_cfg ? out_index(sc, t->vpin) : -1;
  if (out_index(sc, vpin) < 0) {               // not one of ours (or moved to a vpin on another node)
    if (old_o >= 0) forget(sc, t);
    else {
      logf_(sc, "turnout %d: vpin %u isn't on this node (%u-%u)", id, vpin, sc->first_vpin,
            sc->first_vpin + sc->nout - 1);
      drop(sc, t);
    }
    return true;
  }
  if (old_o >= 0 && old_o != out_index(sc, vpin)) release(sc, old_o, t);   // moved to another output here
  for (int i = 0; i < sc->nt; i++)
    if (&sc->t[i] != t && sc->t[i].have_cfg && sc->t[i].vpin == vpin)
      logf_(sc, "turnouts %d and %d both use vpin %u: the last one to change wins", sc->t[i].id, id, vpin);
  t->vpin = vpin; t->closed = closed; t->thrown = thrown; t->profile = prof;
  t->have_cfg = true;
  move(sc, t);
  return true;
}

void sc_tick(servo_core_t *sc, unsigned ms) {
  for (int o = 0; o < sc->nout; o++) {
    sc_motion_t *m = &sc->m[o];
    if (!m->on) continue;
    if (m->moving) {
      m->t_ms = (uint16_t)(m->t_ms + ms > 60000 ? 60000 : m->t_ms + ms);
      m->pos = (int16_t)(m->from + (m->to - m->from) * share(m) / 1000);
      if (m->t_ms >= m->dur_ms) {
        m->pos = m->to;
        m->moving = false;
        m->hold_ms = 0;
        logf_(sc, "turnout %d: output %d at %d", m->turnout, o, m->pos);
      }
    } else if (sc->off_after_ms && !(m->profile & SC_NO_POWER_OFF)) {
      m->hold_ms = (uint16_t)(m->hold_ms + ms > 60000 ? 60000 : m->hold_ms + ms);
      if (m->hold_ms >= sc->off_after_ms) {
        m->on = false;
        if (m->sent) { m->sent = 0; if (sc->out) sc->out(sc->ctx, o, 0); }
        continue;
      }
    }
    if (m->sent != m->pos) {
      m->sent = m->pos;
      if (sc->out) sc->out(sc->ctx, o, m->pos);
    }
  }
}
