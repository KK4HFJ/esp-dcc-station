// mqtt_link.c: the station on MQTT, so ESP32 nodes, panels and n8n follow it without the
// Python bridge. Same topics and payloads as dccex_mqtt_bridge.py (layout_mqtt does the
// mapping), and by default the same status topic, layout/bridge/status, so nodes that watch
// the bridge work unchanged. Don't run the Python bridge at the same time.
//
// menuconfig -> esp-dcc-station: broker URI (mqtt://host:1883 or mqtts://host:8883), login,
// prefix. For mqtts, put the broker's CA certificate in main/mqtt_ca.pem (not committed).
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "mqtt_client.h"
#include "esp_wifi.h"
#include "sdkconfig.h"
#include "app.h"
#include "layout_mqtt.h"

static const char *TAG = "mqtt";
static esp_mqtt_client_handle_t client;
static layout_mqtt_t lm;
static volatile bool connected;

#ifdef HAVE_MQTT_CA
extern const char mqtt_ca_pem_start[] asm("_binary_mqtt_ca_pem_start");
#endif

static void status_topic(char *out, size_t n) {
  snprintf(out, n, "%s/%s", CONFIG_STATION_MQTT_PREFIX, CONFIG_STATION_MQTT_STATUS_TOPIC);
}

// layout_mqtt's publish callback. Called with the station mutex held, from any task, so
// enqueue (the MQTT task sends it) rather than publish.
static void lm_pub(void *ctx, const char *topic, const char *payload, bool retain) {
  (void)ctx;
  if (!connected) return;
  esp_mqtt_client_enqueue(client, topic, payload, 0, 0, retain, true);
}

void mqtt_link_station_text(const char *text) {   // station mutex held
  if (client) lm_station_text(&lm, text);
}

// A turnout was defined or deleted (<T ...>): clear its topics now, or publish its name and
// settings from current_task. This runs inside station_command, so asking the station again here
// would nest a second station_command on the caller's stack: the ids wait for current_task.
static int pending[8], npending;

void mqtt_link_turnout_changed(int id, bool deleted) {   // station mutex held
  if (!client) return;
  if (deleted) { lm_turnout_deleted(&lm, id); return; }
  for (int i = 0; i < npending; i++) if (pending[i] == id) return;
  if (npending < (int)(sizeof pending / sizeof pending[0])) pending[npending++] = id;
}

static void publish_pending(void) {                     // station mutex held
  char cmd[24];
  for (int i = 0; i < npending; i++) {
    snprintf(cmd, sizeof cmd, "JT %d", pending[i]);
    station_command(&g_station, CLIENT_MQTT, cmd);
    snprintf(cmd, sizeof cmd, "T %d X", pending[i]);
    station_command(&g_station, CLIENT_MQTT, cmd);
  }
  npending = 0;
}

// After every (re)connect: for 3 s, collect the turnout ids that have a retained state topic on
// the broker (subscribed to <prefix>/turnout/+); then clear the topics of any the station doesn't
// have. Deleting a turnout clears its topics at once, but not if MQTT was down at the time, or if
// <e> erased the saved list and the station restarted with the demo turnouts (bench, 3 Dec).
#define RECONCILE_MS 3000
static int seen[64], nseen;
static int64_t reconcile_at;                            // esp_timer µs; 0 = not collecting

static void reconcile(void) {                           // station mutex held
  for (int i = 0; i < nseen; i++) {
    bool have = false;
    for (int k = 0; k < g_station.nturnouts && !have; k++) have = g_station.turnouts[k].id == seen[i];
    if (have) continue;
    ESP_LOGI(TAG, "turnout %d is retained on the broker but not defined here: clearing its topics", seen[i]);
    lm_turnout_deleted(&lm, seen[i]);
  }
  nseen = 0;
}

// Everything the station knows, published again (after every (re)connect).
static void sync_all(void) {
  char cmd[24];
  xSemaphoreTake(g_station_mutex, portMAX_DELAY);
  lm_reset_published(&lm);
  station_command(&g_station, CLIENT_MQTT, "s");                 // <i>, power, every <H>
  for (int i = 0; i < g_station.nturnouts; i++) {
    snprintf(cmd, sizeof cmd, "JT %d", (int)g_station.turnouts[i].id); // names
    station_command(&g_station, CLIENT_MQTT, cmd);
    snprintf(cmd, sizeof cmd, "T %d X", (int)g_station.turnouts[i].id);  // servo / vpin settings
    station_command(&g_station, CLIENT_MQTT, cmd);
  }
  for (int i = 0; i < SCHED_MAX_LOCOS; i++) {
    uint16_t cab = g_station.sched->locos[i].cab;
    if (cab) { snprintf(cmd, sizeof cmd, "t %u", cab); station_command(&g_station, CLIENT_MQTT, cmd); }
  }
  xSemaphoreGive(g_station_mutex);
}

static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data) {
  (void)arg; (void)base;
  esp_mqtt_event_handle_t e = data;
  char topic[128], payload[128], cmd[64], st[96];
  switch ((esp_mqtt_event_id_t)id) {
    case MQTT_EVENT_CONNECTED:
      ESP_LOGI(TAG, "connected to %s", CONFIG_STATION_MQTT_URI);
      connected = true;
      for (int i = 0; lm_subscriptions[i]; i++) {
        snprintf(topic, sizeof topic, "%s/%s", CONFIG_STATION_MQTT_PREFIX, lm_subscriptions[i]);
        esp_mqtt_client_subscribe(client, topic, 0);
      }
      xSemaphoreTake(g_station_mutex, portMAX_DELAY);
      nseen = 0;
      reconcile_at = esp_timer_get_time() + RECONCILE_MS * 1000LL;
      xSemaphoreGive(g_station_mutex);
      snprintf(topic, sizeof topic, "%s/turnout/+", CONFIG_STATION_MQTT_PREFIX);
      esp_mqtt_client_subscribe(client, topic, 0);
      sync_all();
      // "online" goes last, queued behind the sync, so a node that sees it already has fresh
      // power, turnout and loco state (not the retained state from before a restart).
      status_topic(st, sizeof st);
      esp_mqtt_client_enqueue(client, st, "online", 0, 1, 1, true);
      break;
    case MQTT_EVENT_DISCONNECTED:
      if (connected) ESP_LOGW(TAG, "disconnected; retrying");
      connected = false;
      break;
    case MQTT_EVENT_DATA:
      if (e->total_data_len != e->data_len || e->topic_len >= (int)sizeof topic || e->data_len >= (int)sizeof payload) break;
      memcpy(topic, e->topic, e->topic_len); topic[e->topic_len] = 0;
      memcpy(payload, e->data, e->data_len); payload[e->data_len] = 0;
      if (e->retain && payload[0]) {                    // a retained turnout state: note its id
        int tid = lm_turnout_topic_id(&lm, topic);
        if (tid >= 0) {
          xSemaphoreTake(g_station_mutex, portMAX_DELAY);
          bool dup = false;
          for (int i = 0; i < nseen && !dup; i++) dup = seen[i] == tid;
          if (reconcile_at && !dup && nseen < (int)(sizeof seen / sizeof seen[0])) seen[nseen++] = tid;
          xSemaphoreGive(g_station_mutex);
          break;
        }
      }
      if (lm_command(&lm, topic, payload, cmd, sizeof cmd)) {
        ESP_LOGI(TAG, "%s %s -> <%s>", topic, payload, cmd);
        xSemaphoreTake(g_station_mutex, portMAX_DELAY);
        station_command(&g_station, CLIENT_MQTT, cmd);
        xSemaphoreGive(g_station_mutex);
      }
      break;
    default:
      break;
  }
}

// Track current, every 2 s, like the bridge's <JI> poll (real values come with phase 4),
// and the Wi-Fi signal every 30 s.
static void current_task(void *arg) {
  (void)arg;
  unsigned n = 0;
  bool crash_sent = false;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(2000));
    if (!connected) continue;
    xSemaphoreTake(g_station_mutex, portMAX_DELAY);
    if (!crash_sent && g_crash[0]) lm_station_text(&lm, g_crash);   // once per boot, on cs/diag
    crash_sent = true;
    publish_pending();
    if (reconcile_at && esp_timer_get_time() >= reconcile_at) {
      char t[96];
      snprintf(t, sizeof t, "%s/turnout/+", CONFIG_STATION_MQTT_PREFIX);
      esp_mqtt_client_unsubscribe(client, t);
      reconcile_at = 0;
      reconcile();
    }
    station_command(&g_station, CLIENT_MQTT, "JI");
    // Every 30 s, the Wi-Fi link on cs/diag (to tell a weak link from a slow broker).
    if (++n % 15 == 1) {
      wifi_ap_record_t ap;
      char line[96];
      if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK)
        snprintf(line, sizeof line, "<* Wi-Fi RSSI %d dBm, channel %u, AP %02x:%02x:%02x:%02x:%02x:%02x *>", ap.rssi,
                 ap.primary, ap.bssid[0], ap.bssid[1], ap.bssid[2], ap.bssid[3], ap.bssid[4], ap.bssid[5]);
      else
        snprintf(line, sizeof line, "<* Wi-Fi not associated *>");
      lm_station_text(&lm, line);
    }
    xSemaphoreGive(g_station_mutex);
  }
}

void mqtt_link_start(void) {
  if (!CONFIG_STATION_MQTT_URI[0] || !CONFIG_STATION_WIFI_SSID[0]) {
    ESP_LOGI(TAG, "no MQTT broker set (menuconfig -> esp-dcc-station): MQTT off");
    return;
  }
  lm_init(&lm, CONFIG_STATION_MQTT_PREFIX, lm_pub, NULL);
  static char will[96];
  status_topic(will, sizeof will);
  esp_mqtt_client_config_t cfg = {
      .broker.address.uri = CONFIG_STATION_MQTT_URI,
#ifdef HAVE_MQTT_CA
      .broker.verification.certificate = mqtt_ca_pem_start,
#ifdef CONFIG_STATION_MQTT_SKIP_CN_CHECK   // a bool that's off isn't defined at all
      .broker.verification.skip_cert_common_name_check = true,
#endif
#endif
      .credentials.username = CONFIG_STATION_MQTT_USER[0] ? CONFIG_STATION_MQTT_USER : NULL,
      .credentials.authentication.password = CONFIG_STATION_MQTT_PASSWORD[0] ? CONFIG_STATION_MQTT_PASSWORD : NULL,
      .credentials.client_id = CONFIG_STATION_HOSTNAME,
      .session.last_will = {.topic = will, .msg = "offline", .qos = 1, .retain = 1},
      .session.keepalive = 30,
      .network.reconnect_timeout_ms = 5000,
      .network.timeout_ms = 20000,   // default 10 s: TLS handshakes at -84 dBm were being abandoned
  };
  client = esp_mqtt_client_init(&cfg);
  esp_mqtt_client_register_event(client, ESP_EVENT_ANY_ID, on_event, NULL);
  esp_mqtt_client_start(client);
  // 6 KB: station_command -> layout_mqtt -> esp-mqtt, and a log line from esp-mqtt on that path
  // (newlib's vfprintf takes ~1.5 KB), overflowed 3 KB on board B (2 Dec, e1bcdf8, 35 min in).
  xTaskCreate(current_task, "mqtt_current", 6144, NULL, 3, NULL);
}
