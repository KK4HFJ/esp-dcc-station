// layout_mqtt.h: the station's side of the connected layout. Turns what the station tells
// its clients (<p>, <l>, <H>, <jT>, <jI>, <i>) into the same retained MQTT topics that
// dccex_mqtt_bridge.py publishes, and turns ".../set" messages back into station commands.
// Plain C, no MQTT library in it: tested on a PC (test/host/test_layout_mqtt.c).
//
//   <prefix>/cs/info                 DCC-EX V-5.6.6 / ESP32-S3 / esp-dcc-station G-...
//   <prefix>/power/main|prog|join    ON / OFF
//   <prefix>/turnout/<id>            C / T          <prefix>/turnout/<id>/name   description
//   <prefix>/turnout/<id>/servo      {"vpin":100,"closed":205,"thrown":410,"profile":2}  (SERVO turnouts)
//   <prefix>/turnout/<id>/vpin       120  (VPIN turnouts; both from the <T id X> reply)
//   <prefix>/loco/<cab>              {"speed":55,"dir":"F","estop":false,"functions":17}
//   <prefix>/loco/<cab>/f<n>         0 / 1  (F0-F28: all on a cab's first sighting, then changes)
//   <prefix>/current/main|prog       mA or SHORT (not retained)
//   <prefix>/cs/diag                 <* ... *> diagnostic lines (not retained)
// Commands: power/set ON|OFF|JOIN, turnout/<id>/set T|C|THROW|CLOSE|1|0,
//   loco/<cab>/set {"speed":40,"dir":"F"} | STOP | ESTOP, loco/<cab>/f<n>/set 1|0, estop/set
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define LM_MAX_LOCOS 50
#define LM_MAX_TURNOUTS 64
#define LM_MAX_FN 28

// publish(topic, payload, retain). Topic is complete (prefix included).
typedef void (*lm_publish_fn)(void *ctx, const char *topic, const char *payload, bool retain);

typedef struct {
  uint16_t cab;                    // 0 = free
  uint8_t speed_byte;
  uint32_t fmap;
  bool published;
} lm_loco_t;

typedef struct {
  char prefix[32];
  lm_publish_fn publish;
  void *ctx;
  int8_t power[3];                 // main, prog, join: -1 unknown, 0 off, 1 on
  int8_t power_sent[3];
  lm_loco_t locos[LM_MAX_LOCOS];
  struct { int id; char state; char sent; } turnouts[LM_MAX_TURNOUTS];
  int nturnouts;
  char info[96];
  bool info_sent;
} layout_mqtt_t;

void lm_init(layout_mqtt_t *lm, const char *prefix, lm_publish_fn publish, void *ctx);
// MQTT (re)connected: forget what was published, so everything goes out again (unlike the
// Python bridge, this includes every loco's f<n> topics, in case the broker lost them).
void lm_reset_published(layout_mqtt_t *lm);
// A turnout was deleted: clear its retained topics (an empty retained message) and forget it.
void lm_turnout_deleted(layout_mqtt_t *lm, int id);
// <prefix>/turnout/<id> (a turnout's state topic) -> id; anything else (…/name, …/set, another
// prefix, not a number) -> -1. Used after a (re)connect to find retained topics of turnouts
// the station no longer has (deleted while offline, or erased with <e> before a restart).
int lm_turnout_topic_id(const layout_mqtt_t *lm, const char *topic);
// Feed text the station sent (one or more "<...>" messages, any line breaks).
void lm_station_text(layout_mqtt_t *lm, const char *text);
// An MQTT message arrived. If it's a command, write the station command (without < >)
// into out and return true.
bool lm_command(layout_mqtt_t *lm, const char *topic, const char *payload, char *out, size_t n);
// The topic filters to subscribe to, NULL-terminated (relative to the prefix).
extern const char *const lm_subscriptions[];
