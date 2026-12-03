// layout_mqtt.c: see layout_mqtt.h. A C port of dccex_mqtt_bridge.py's reply() and on_message().
#include "layout_mqtt.h"
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

const char *const lm_subscriptions[] = {"power/set", "turnout/+/set", "loco/+/set", "loco/+/+/set", "estop/set", NULL};

void lm_init(layout_mqtt_t *lm, const char *prefix, lm_publish_fn publish, void *ctx) {
  memset(lm, 0, sizeof *lm);
  snprintf(lm->prefix, sizeof lm->prefix, "%s", prefix);
  lm->publish = publish;
  lm->ctx = ctx;
  for (int i = 0; i < 3; i++) lm->power[i] = lm->power_sent[i] = -1;
}

int lm_turnout_topic_id(const layout_mqtt_t *lm, const char *topic) {
  size_t pl = strlen(lm->prefix);
  if (strncmp(topic, lm->prefix, pl) || strncmp(topic + pl, "/turnout/", 9)) return -1;
  const char *p = topic + pl + 9;
  if (!*p) return -1;
  long id = 0;
  for (; *p; p++) {
    if (*p < '0' || *p > '9' || id > 32767) return -1;
    id = id * 10 + (*p - '0');
  }
  return id <= 32767 ? (int)id : -1;
}

void lm_reset_published(layout_mqtt_t *lm) {
  for (int i = 0; i < 3; i++) lm->power_sent[i] = -1;
  for (int i = 0; i < LM_MAX_LOCOS; i++) lm->locos[i].published = false;
  for (int i = 0; i < lm->nturnouts; i++) lm->turnouts[i].sent = 0;
  lm->info_sent = false;
}

static void pub(layout_mqtt_t *lm, const char *sub, const char *payload, bool retain) {
  char topic[96];
  snprintf(topic, sizeof topic, "%s/%s", lm->prefix, sub);
  if (lm->publish) lm->publish(lm->ctx, topic, payload, retain);
}

void lm_turnout_deleted(layout_mqtt_t *lm, int id) {
  static const char *const tails[] = {"", "/name", "/servo", "/vpin"};
  char topic[40];
  for (int i = 0; i < 4; i++) {                    // an empty retained message clears the topic
    snprintf(topic, sizeof topic, "turnout/%d%s", id, tails[i]);
    pub(lm, topic, "", true);
  }
  for (int i = 0; i < lm->nturnouts; i++) {
    if (lm->turnouts[i].id != id) continue;
    lm->turnouts[i] = lm->turnouts[--lm->nturnouts];
    break;
  }
}


// ---- station -> MQTT ------------------------------------------------------------------
static void power_publish(layout_mqtt_t *lm) {
  static const char *names[3] = {"power/main", "power/prog", "power/join"};
  for (int i = 0; i < 3; i++)
    if (lm->power[i] >= 0 && lm->power[i] != lm->power_sent[i]) {
      pub(lm, names[i], lm->power[i] ? "ON" : "OFF", true);
      lm->power_sent[i] = lm->power[i];
    }
}

static void on_power(layout_mqtt_t *lm, const char *body) {   // body after 'p'
  if (body[0] != '0' && body[0] != '1') return;
  int on = body[0] == '1';
  const char *rest = body + 1;
  while (*rest == ' ') rest++;
  if (!strcmp(rest, "A")) lm->power[0] = on;
  else if (!strcmp(rest, "B")) lm->power[1] = on;
  else if (!*rest) { lm->power[0] = lm->power[1] = on; if (!on) lm->power[2] = 0; }
  else if (!strcmp(rest, "MAIN")) { lm->power[0] = on; lm->power[2] = 0; }
  else if (!strcmp(rest, "PROG")) { lm->power[1] = on; lm->power[2] = 0; }
  else if (!strcmp(rest, "JOIN")) { lm->power[0] = lm->power[1] = lm->power[2] = 1; }
  else return;
  power_publish(lm);
}

static lm_loco_t *loco(layout_mqtt_t *lm, uint16_t cab) {
  lm_loco_t *free_slot = NULL;
  for (int i = 0; i < LM_MAX_LOCOS; i++) {
    if (lm->locos[i].cab == cab) return &lm->locos[i];
    if (!lm->locos[i].cab && !free_slot) free_slot = &lm->locos[i];
  }
  if (free_slot) { memset(free_slot, 0, sizeof *free_slot); free_slot->cab = cab; }
  return free_slot;
}

static void on_loco(layout_mqtt_t *lm, const char *args) {     // "cab slot speedByte fmap"
  long cab, slot, sb; unsigned long fmap;
  if (sscanf(args, "%ld %ld %ld %lu", &cab, &slot, &sb, &fmap) != 4 || cab <= 0 || cab > 10239) return;
  lm_loco_t *l = loco(lm, (uint16_t)cab);
  if (!l) return;
  bool first = !l->published;
  uint32_t old = l->fmap;
  if (!first && l->speed_byte == (uint8_t)sb && l->fmap == (uint32_t)fmap) return;   // nothing new
  char topic[40], json[96];
  int dcc = (int)(sb & 0x7F);
  snprintf(topic, sizeof topic, "loco/%ld", cab);
  snprintf(json, sizeof json, "{\"speed\": %d, \"dir\": \"%s\", \"estop\": %s, \"functions\": %lu}",
           dcc <= 1 ? 0 : dcc - 1, (sb & 0x80) ? "F" : "R", dcc == 1 ? "true" : "false", fmap);
  if (first || l->speed_byte != (uint8_t)sb || l->fmap != (uint32_t)fmap) pub(lm, topic, json, true);
  for (int n = 0; n <= LM_MAX_FN; n++) {
    int bit = (int)((fmap >> n) & 1);
    if (first || (int)((old >> n) & 1) != bit) {
      snprintf(topic, sizeof topic, "loco/%ld/f%d", cab, n);
      pub(lm, topic, bit ? "1" : "0", true);
    }
  }
  l->speed_byte = (uint8_t)sb;
  l->fmap = (uint32_t)fmap;
  l->published = true;
}

static void turnout_state(layout_mqtt_t *lm, int id, char st) {
  int k = -1;
  for (int i = 0; i < lm->nturnouts; i++) if (lm->turnouts[i].id == id) k = i;
  if (k < 0) {
    if (lm->nturnouts >= LM_MAX_TURNOUTS) return;
    k = lm->nturnouts++;
    lm->turnouts[k].id = id;
    lm->turnouts[k].sent = 0;
  }
  lm->turnouts[k].state = st;
  if (lm->turnouts[k].sent != st) {
    char topic[32], p[2] = {st, 0};
    snprintf(topic, sizeof topic, "turnout/%d", id);
    pub(lm, topic, p, true);
    lm->turnouts[k].sent = st;
  }
}

static void message(layout_mqtt_t *lm, char *body) {
  while (*body == ' ') body++;
  if (!*body) return;
  if (body[0] == '*') {                                         // <* text *> -> cs/diag (not retained)
    char *b = body, *e = body + strlen(body);
    while (*b == '*' || *b == ' ') b++;
    while (e > b && (e[-1] == '*' || e[-1] == ' ')) *--e = 0;
    pub(lm, "cs/diag", b, false);
    return;
  }
  if (!strncmp(body, "iDCC-EX", 7)) {
    if (!lm->info_sent || strcmp(lm->info, body + 1)) {
      snprintf(lm->info, sizeof lm->info, "%s", body + 1);
      pub(lm, "cs/info", lm->info, true);
      lm->info_sent = true;
    }
    return;
  }
  if (body[0] == 'p') { on_power(lm, body + 1); return; }
  if (body[0] == 'l') { on_loco(lm, body + 1); return; }
  if (body[0] == 'H') {
    int id, st; char extra[8];
    unsigned vpin, thrown, closed, profile;
    if (sscanf(body + 1, "%d %d %7s", &id, &st, extra) == 2) turnout_state(lm, id, st ? 'T' : 'C');
    else if (sscanf(body + 1, "%d SERVO %u %u %u %u %d", &id, &vpin, &thrown, &closed, &profile, &st) == 6) {
      // <H id SERVO vpin thrown closed profile state> (the <T id X> reply): what a servo node needs
      char topic[40], v[96];
      snprintf(topic, sizeof topic, "turnout/%d/servo", id);
      snprintf(v, sizeof v, "{\"vpin\":%u,\"closed\":%u,\"thrown\":%u,\"profile\":%u}", vpin, closed, thrown, profile);
      pub(lm, topic, v, true);
      turnout_state(lm, id, st ? 'T' : 'C');
    } else if (sscanf(body + 1, "%d VPIN %u %d", &id, &vpin, &st) == 3) {
      char topic[40], v[12];
      snprintf(topic, sizeof topic, "turnout/%d/vpin", id);
      snprintf(v, sizeof v, "%u", vpin);
      pub(lm, topic, v, true);
      turnout_state(lm, id, st ? 'T' : 'C');
    }
    return;
  }
  if (!strncmp(body, "jT", 2)) {                               // <jT id C|T "desc">
    int id; char st; int used = 0;
    if (sscanf(body + 2, "%d %c %n", &id, &st, &used) >= 2 && (st == 'C' || st == 'T') && used) {
      turnout_state(lm, id, st);
      const char *q = strchr(body + 2 + used, '"');
      if (q) {
        const char *e = strchr(q + 1, '"');
        if (e && e > q + 1) {
          char name[48], topic[40];
          snprintf(name, sizeof name, "%.*s", (int)(e - q - 1), q + 1);
          snprintf(topic, sizeof topic, "turnout/%d/name", id);
          pub(lm, topic, name, true);
        }
      }
    }
    return;
  }
  if (!strncmp(body, "jI", 2)) {
    long a = 0, b = 0;
    int k = sscanf(body + 2, "%ld %ld", &a, &b);
    char v[16];
    if (k >= 1) { snprintf(v, sizeof v, "%ld", a); pub(lm, "current/main", a == -1 ? "SHORT" : v, false); }
    if (k >= 2) { snprintf(v, sizeof v, "%ld", b); pub(lm, "current/prog", b == -1 ? "SHORT" : v, false); }
  }
}

void lm_station_text(layout_mqtt_t *lm, const char *text) {
  char body[256];                  // the longest: a crash summary with its backtrace
  for (const char *p = text; (p = strchr(p, '<')); ) {
    const char *e = strchr(p, '>');
    if (!e) return;
    size_t n = (size_t)(e - p - 1);
    if (n >= sizeof body) n = sizeof body - 1;
    memcpy(body, p + 1, n);
    body[n] = 0;
    message(lm, body);
    p = e + 1;
  }
}

// ---- MQTT -> station ------------------------------------------------------------------
static void upper(char *s) { for (; *s; s++) *s = (char)toupper((unsigned char)*s); }

static int direction(layout_mqtt_t *lm, uint16_t cab) {
  for (int i = 0; i < LM_MAX_LOCOS; i++) if (lm->locos[i].cab == cab) return (lm->locos[i].speed_byte & 0x80) ? 1 : 0;
  return 1;                                                    // a new loco: forward
}

// A tiny reader for {"speed": 40, "dir": "F"} (any order, spaces allowed).
static bool json_num(const char *j, const char *key, long *v) {
  char pat[24];
  snprintf(pat, sizeof pat, "\"%s\"", key);
  const char *p = strstr(j, pat);
  if (!p || !(p = strchr(p + strlen(pat), ':'))) return false;
  char *end;
  *v = strtol(p + 1, &end, 10);
  return end != p + 1;
}

static bool json_str_first(const char *j, const char *key, char *c) {
  char pat[24];
  snprintf(pat, sizeof pat, "\"%s\"", key);
  const char *p = strstr(j, pat);
  if (!p || !(p = strchr(p + strlen(pat), ':')) || !(p = strchr(p, '"'))) return false;
  *c = (char)toupper((unsigned char)p[1]);
  return true;
}

bool lm_command(layout_mqtt_t *lm, const char *topic, const char *payload, char *out, size_t n) {
  size_t pl = strlen(lm->prefix);
  if (strncmp(topic, lm->prefix, pl) || topic[pl] != '/') return false;
  const char *t = topic + pl + 1;
  char up[64];
  snprintf(up, sizeof up, "%s", payload);
  // trim
  char *s = up; while (isspace((unsigned char)*s)) s++;
  memmove(up, s, strlen(s) + 1);
  for (int k = (int)strlen(up) - 1; k >= 0 && isspace((unsigned char)up[k]); k--) up[k] = 0;
  char raw[64];
  snprintf(raw, sizeof raw, "%s", up);
  upper(up);

  if (!strcmp(t, "power/set")) {
    if (!strcmp(up, "ON")) snprintf(out, n, "1");
    else if (!strcmp(up, "OFF")) snprintf(out, n, "0");
    else if (!strcmp(up, "JOIN")) snprintf(out, n, "1 JOIN");
    else return false;
    return true;
  }
  if (!strcmp(t, "estop/set")) { snprintf(out, n, "!"); return true; }

  int id, cab, fn; char tail[16];
  if (sscanf(t, "turnout/%d/%15s", &id, tail) == 2 && !strcmp(tail, "set")) {
    int st;
    if (!strcmp(up, "T") || !strcmp(up, "THROW") || !strcmp(up, "THROWN") || !strcmp(up, "1")) st = 1;
    else if (!strcmp(up, "C") || !strcmp(up, "CLOSE") || !strcmp(up, "CLOSED") || !strcmp(up, "0")) st = 0;
    else return false;
    snprintf(out, n, "T %d %d", id, st);
    return true;
  }
  if (sscanf(t, "loco/%d/f%d/%15s", &cab, &fn, tail) == 3 && !strcmp(tail, "set")) {
    if (fn < 0 || fn > 68) return false;
    bool on = !strcmp(up, "1") || !strcmp(up, "ON") || !strcmp(up, "TRUE");
    snprintf(out, n, "F %d %d %d", cab, fn, on ? 1 : 0);
    return true;
  }
  if (sscanf(t, "loco/%d/%15s", &cab, tail) == 2 && !strcmp(tail, "set")) {
    if (cab <= 0) return false;
    int d = direction(lm, (uint16_t)cab);
    if (!strcmp(up, "ESTOP")) { snprintf(out, n, "t %d -1 %d", cab, d); return true; }
    if (!strcmp(up, "STOP")) { snprintf(out, n, "t %d 0 %d", cab, d); return true; }
    long sp; char dc;
    if (!json_num(raw, "speed", &sp)) sp = 0;
    if (sp < -1) sp = -1;
    if (sp > 126) sp = 126;
    if (json_str_first(raw, "dir", &dc)) d = dc == 'F' ? 1 : 0;
    snprintf(out, n, "t %d %ld %d", cab, sp, d);
    return true;
  }
  return false;
}
