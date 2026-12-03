// Host test for phase 5's MQTT topics: servo/vpin turnout settings and deleted turnouts,
// from station commands through layout_mqtt (as mqtt_link.c wires them). From test/host:
//   cc -std=c11 -Wall -Wextra -I../../components/dcc_core/include -I../../components/dcc_station/include
//      -I../../components/layout_mqtt/include ../../components/dcc_core/*.c ../../components/dcc_station/*.c
//      ../../components/layout_mqtt/layout_mqtt.c test_layout_mqtt.c -o test_layout_mqtt
#include <stdio.h>
#include <string.h>
#include "station.h"
#include "layout_mqtt.h"

static int fails;
#define CHECK(c, msg) do { if (c) printf("ok:   %s\n", msg); else { printf("FAIL: %s\n", msg); fails++; } } while (0)

static layout_mqtt_t lm;
static station_t st;
static char pubs[4096];

static void pub(void *ctx, const char *t, const char *p, bool r) {
  (void)ctx;
  char line[256];
  snprintf(line, sizeof line, "%s=%s%s\n", t, p, r ? "" : " (not retained)");
  strncat(pubs, line, sizeof pubs - strlen(pubs) - 1);
}
// mqtt_link.c: replies to CLIENT_MQTT and broadcasts go to layout_mqtt
static void to_lm(void *ctx, int c, const char *t) { (void)ctx; (void)c; lm_station_text(&lm, t); }
static void to_lm_b(void *ctx, const char *t) { (void)ctx; lm_station_text(&lm, t); }
// mqtt_link_turnout_changed()
static void changed(void *ctx, int id, bool deleted) {
  (void)ctx;
  char c[24];
  if (deleted) { lm_turnout_deleted(&lm, id); return; }
  snprintf(c, sizeof c, "JT %d", id); station_command(&st, 1, c);
  snprintf(c, sizeof c, "T %d X", id); station_command(&st, 1, c);
}

static const char *cmd(const char *c) { pubs[0] = 0; station_command(&st, 1, c); return pubs; }

int main(void) {
  static scheduler_t s;
  scheduler_init(&s);
  station_io_t io = {to_lm, to_lm_b, NULL, NULL, NULL, NULL, changed};
  station_init(&st, &s, &io, "ESP32-S3");
  lm_init(&lm, "layout", pub, NULL);

  const char *p = cmd("T 10 SERVO 100 205 410 2 \"Crossover\"");
  CHECK(strstr(p, "layout/turnout/10/name=Crossover\n") != NULL, "defining a servo turnout publishes its name");
  CHECK(strstr(p, "layout/turnout/10/servo={\"vpin\":100,\"closed\":205,\"thrown\":410,\"profile\":2}\n") != NULL,
        "  and its settings for the servo node, retained");
  CHECK(strstr(p, "layout/turnout/10=C\n") != NULL, "  and its state");
  p = cmd("T 10 T");
  CHECK(!strcmp(p, "layout/turnout/10=T\n"), "throwing it publishes turnout/10 = T, nothing else");
  p = cmd("T 10 SERVO 100 215 400 3");
  CHECK(strstr(p, "\"closed\":215,\"thrown\":400,\"profile\":3") && !strstr(p, "turnout/10=T"),
        "new positions: the settings again; the state hasn't changed, so it isn't republished");
  p = cmd("T 11 VPIN 120");
  CHECK(strstr(p, "layout/turnout/11/vpin=120\n") && strstr(p, "layout/turnout/11=C\n"), "a VPIN turnout publishes its vpin and state");
  p = cmd("T 7 DCC 99");
  CHECK(strstr(p, "layout/turnout/7=C\n") && !strstr(p, "/servo") && !strstr(p, "/vpin"), "a DCC turnout: just the state");
  p = cmd("T 10");
  CHECK(strstr(p, "layout/turnout/10=\n") && strstr(p, "layout/turnout/10/name=\n") && strstr(p, "layout/turnout/10/servo=\n") &&
        strstr(p, "layout/turnout/10/vpin=\n"),
        "deleting it clears all four retained topics (empty retained messages)");
  p = cmd("T 10 SERVO 100 205 410 2");
  CHECK(strstr(p, "layout/turnout/10=C\n") != NULL, "  and a turnout 10 defined again is published fresh");

  // lm_turnout_topic_id(): which retained topics are turnout states (for the reconnect clean-up)
  CHECK(lm_turnout_topic_id(&lm, "layout/turnout/7") == 7 && lm_turnout_topic_id(&lm, "layout/turnout/0") == 0 &&
        lm_turnout_topic_id(&lm, "layout/turnout/32767") == 32767,
        "turnout state topics give their id (7, 0, 32767)");
  CHECK(lm_turnout_topic_id(&lm, "layout/turnout/7/name") < 0 && lm_turnout_topic_id(&lm, "layout/turnout/7/set") < 0 &&
        lm_turnout_topic_id(&lm, "layout/turnout/") < 0 && lm_turnout_topic_id(&lm, "layout/turnout/x7") < 0 &&
        lm_turnout_topic_id(&lm, "layout/turnout/32768") < 0 && lm_turnout_topic_id(&lm, "layout/turnout/99999999999") < 0 &&
        lm_turnout_topic_id(&lm, "other/turnout/7") < 0 && lm_turnout_topic_id(&lm, "layoutx/turnout/7") < 0 &&
        lm_turnout_topic_id(&lm, "layout/loco/7") < 0,
        "not turnout states: /name, /set, no id, not a number, over 32767, another prefix, a loco topic");

  printf(fails ? "\n%d FAILED\n" : "\nall passed\n", fails);
  return fails != 0;
}
