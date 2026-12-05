// crossing-node: one grade crossing (phase 5c). The logic is components/crossing_core (plain C,
// tested on a PC); this file wires it to the sensors, lamps, bell and gate, and to MQTT:
//   <prefix>/crossing/<id>/state   idle / flashing / lowering / down / raising   (retained)
//   <prefix>/crossing/<id>/mode    auto / on / off                              (retained)
//   <prefix>/crossing/<id>/set     AUTO / ON / OFF  (from a panel; ON forces it on for testing)
//   <prefix>/node/<hostname>/status  online / offline (Last Will)   .../diag  log lines
// Sensors: each of A, I, B is a GPIO (an IR module between the rails) or, for the layout simulator,
// the topic <prefix>/sim/ir/<name> ({"covered":true} or 1/0).
// One task does everything every 20 ms: wired sensors, queued MQTT messages, the logic, the outputs.
// If MQTT is lost for CROSSING_FAILSAFE_S the crossing activates (gates fail down).
//
// Build from this folder: idf.py set-target esp32 && idf.py menuconfig && idf.py build flash monitor
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_system.h"
#include "nvs_flash.h"
#include "mqtt_client.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "sdkconfig.h"
#include "crossing_core.h"

static const char *TAG = "crossing";

#ifdef HAVE_MQTT_CA
extern const char mqtt_ca_pem_start[] asm("_binary_mqtt_ca_pem_start");
#endif

typedef struct {
  char topic[96];
  char payload[96];
} msg_t;

static crossing_t cx;
static QueueHandle_t inbox;
static esp_mqtt_client_handle_t client;
static volatile bool connected;
static char status_topic[96], diag_topic[96], state_topic[96], mode_topic[96], set_topic[96];
static char sensor_topic[3][96];
static const int sensor_gpio[3] = {CONFIG_CROSSING_SENSOR_A_GPIO, CONFIG_CROSSING_SENSOR_I_GPIO,
                                   CONFIG_CROSSING_SENSOR_B_GPIO};
static const char *const sensor_name[3] = {CONFIG_CROSSING_SENSOR_A_NAME, CONFIG_CROSSING_SENSOR_I_NAME,
                                           CONFIG_CROSSING_SENSOR_B_NAME};

// ---- outputs ---------------------------------------------------------------------------------
static void out_pin(int gpio, bool on) {
  if (gpio >= 0) gpio_set_level(gpio, on);
}

static void outputs_init(void) {
  const int pins[] = {CONFIG_CROSSING_LAMP_L_GPIO, CONFIG_CROSSING_LAMP_R_GPIO, CONFIG_CROSSING_TIP_GPIO,
                      CONFIG_CROSSING_BELL_GPIO};
  for (size_t i = 0; i < sizeof pins / sizeof pins[0]; i++) {
    if (pins[i] < 0) continue;
    gpio_reset_pin(pins[i]);
    gpio_set_direction(pins[i], GPIO_MODE_OUTPUT);
    gpio_set_level(pins[i], 0);
  }
  if (CONFIG_CROSSING_GATE_GPIO >= 0) {
    ledc_timer_config_t tc = {.speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_12_BIT,
                              .timer_num = LEDC_TIMER_0, .freq_hz = 50, .clk_cfg = LEDC_AUTO_CLK};
    ESP_ERROR_CHECK(ledc_timer_config(&tc));
    ledc_channel_config_t cc = {.gpio_num = CONFIG_CROSSING_GATE_GPIO, .speed_mode = LEDC_LOW_SPEED_MODE,
                                .channel = LEDC_CHANNEL_0, .timer_sel = LEDC_TIMER_0, .duty = 0, .hpoint = 0};
    ESP_ERROR_CHECK(ledc_channel_config(&cc));
  }
  for (int s = 0; s < 3; s++) {
    if (sensor_gpio[s] < 0) continue;
    gpio_reset_pin(sensor_gpio[s]);
    gpio_set_direction(sensor_gpio[s], GPIO_MODE_INPUT);   // the IR module has its own pull-up
  }
}

static void apply(const cx_out_t *o, cx_out_t *last) {
  if (o->lamp_l != last->lamp_l) out_pin(CONFIG_CROSSING_LAMP_L_GPIO, o->lamp_l);
  if (o->lamp_r != last->lamp_r) out_pin(CONFIG_CROSSING_LAMP_R_GPIO, o->lamp_r);
  if (o->tip != last->tip) out_pin(CONFIG_CROSSING_TIP_GPIO, o->tip);
  if (o->bell != last->bell) out_pin(CONFIG_CROSSING_BELL_GPIO, o->bell);
  if (o->gate != last->gate && CONFIG_CROSSING_GATE_GPIO >= 0) {
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, (uint32_t)o->gate);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
  }
  *last = *o;
}

// ---- the task --------------------------------------------------------------------------------
static void log_line(void *ctx, const char *line) {
  (void)ctx;
  ESP_LOGI(TAG, "%s", line);
  if (connected) esp_mqtt_client_enqueue(client, diag_topic, line, 0, 0, 0, true);
}

static void publish(const char *topic, const char *value) {
  if (connected) esp_mqtt_client_enqueue(client, topic, value, 0, 1, 1, true);
}

static void handle(const msg_t *m) {
  if (!strcmp(m->topic, set_topic)) {
    cx_mode_t mode;
    if (cx_parse_mode(m->payload, &mode)) cx_set_mode(&cx, mode);
    else log_line(NULL, "set: expected AUTO, ON or OFF");
    return;
  }
  for (int s = 0; s < 3; s++) {
    if (sensor_gpio[s] >= 0 || strcmp(m->topic, sensor_topic[s])) continue;
    int v = m->payload[0] ? cx_parse_sensor(m->payload) : 0;   // cleared topic = clear
    if (v >= 0) cx_sensor(&cx, s, v);
  }
}

static void crossing_task(void *arg) {
  (void)arg;
  TickType_t wake = xTaskGetTickCount();
  msg_t m;
  cx_out_t last = {.lamp_l = true, .lamp_r = true, .tip = true, .bell = true, .gate = -1};   // force the first apply
  cx_state_t pub_state = (cx_state_t)-1;
  cx_mode_t pub_mode = (cx_mode_t)-1;
  bool was_connected = false;
  for (;;) {
    for (int s = 0; s < 3; s++) {
      if (sensor_gpio[s] < 0) continue;
      int level = gpio_get_level(sensor_gpio[s]);
#ifdef CONFIG_CROSSING_SENSOR_ACTIVE_LOW
      cx_sensor(&cx, s, level == 0);
#else
      cx_sensor(&cx, s, level == 1);
#endif
    }
    while (xQueueReceive(inbox, &m, 0) == pdTRUE) handle(&m);
    bool up = connected;
    cx_link(&cx, up);
    cx_tick(&cx, 20);
    apply(&cx.out, &last);
    if (up && !was_connected) { pub_state = (cx_state_t)-1; pub_mode = (cx_mode_t)-1; }   // republish
    was_connected = up;
    if (up && cx.state != pub_state) { publish(state_topic, cx_state_name(cx.state)); pub_state = cx.state; }
    if (up && cx.mode != pub_mode) { publish(mode_topic, cx_mode_name(cx.mode)); pub_mode = cx.mode; }
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(20));
  }
}

// ---- MQTT ----------------------------------------------------------------------------------
static void on_mqtt(void *arg, esp_event_base_t base, int32_t id, void *data) {
  (void)arg; (void)base;
  esp_mqtt_event_handle_t e = data;
  switch ((esp_mqtt_event_id_t)id) {
    case MQTT_EVENT_CONNECTED:
      ESP_LOGI(TAG, "connected to %s", CONFIG_CROSSING_MQTT_URI);
      esp_mqtt_client_subscribe(client, set_topic, 1);
      for (int s = 0; s < 3; s++)
        if (sensor_gpio[s] < 0) esp_mqtt_client_subscribe(client, sensor_topic[s], 1);
      esp_mqtt_client_enqueue(client, status_topic, "online", 0, 1, 1, true);
      connected = true;
      break;
    case MQTT_EVENT_DISCONNECTED:
      if (connected) ESP_LOGW(TAG, "MQTT disconnected; retrying");
      connected = false;
      break;
    case MQTT_EVENT_DATA: {
      msg_t m;
      if (e->total_data_len != e->data_len || e->topic_len >= (int)sizeof m.topic || e->data_len >= (int)sizeof m.payload)
        break;
      memcpy(m.topic, e->topic, e->topic_len); m.topic[e->topic_len] = 0;
      memcpy(m.payload, e->data, e->data_len); m.payload[e->data_len] = 0;
      if (xQueueSend(inbox, &m, 0) != pdTRUE) ESP_LOGW(TAG, "inbox full: dropped %s", m.topic);
      break;
    }
    default:
      break;
  }
}

static void mqtt_start(void) {
  const char *p = CONFIG_CROSSING_MQTT_PREFIX, *id = CONFIG_CROSSING_ID;
  snprintf(status_topic, sizeof status_topic, "%s/node/%s/status", p, CONFIG_CROSSING_HOSTNAME);
  snprintf(diag_topic, sizeof diag_topic, "%s/node/%s/diag", p, CONFIG_CROSSING_HOSTNAME);
  snprintf(state_topic, sizeof state_topic, "%s/crossing/%s/state", p, id);
  snprintf(mode_topic, sizeof mode_topic, "%s/crossing/%s/mode", p, id);
  snprintf(set_topic, sizeof set_topic, "%s/crossing/%s/set", p, id);
  for (int s = 0; s < 3; s++) snprintf(sensor_topic[s], sizeof sensor_topic[s], "%s/sim/ir/%s", p, sensor_name[s]);
  esp_mqtt_client_config_t cfg = {
      .broker.address.uri = CONFIG_CROSSING_MQTT_URI,
#ifdef HAVE_MQTT_CA
      .broker.verification.certificate = mqtt_ca_pem_start,
#ifdef CONFIG_CROSSING_MQTT_SKIP_CN_CHECK
      .broker.verification.skip_cert_common_name_check = true,
#endif
#endif
      .credentials.username = CONFIG_CROSSING_MQTT_USER[0] ? CONFIG_CROSSING_MQTT_USER : NULL,
      .credentials.authentication.password = CONFIG_CROSSING_MQTT_PASSWORD[0] ? CONFIG_CROSSING_MQTT_PASSWORD : NULL,
      .credentials.client_id = CONFIG_CROSSING_HOSTNAME,
      .session.last_will = {.topic = status_topic, .msg = "offline", .qos = 1, .retain = 1},
      .session.keepalive = 30,
      .network.reconnect_timeout_ms = 5000,
      .network.timeout_ms = 20000,
  };
  client = esp_mqtt_client_init(&cfg);
  esp_mqtt_client_register_event(client, ESP_EVENT_ANY_ID, on_mqtt, NULL);
  esp_mqtt_client_start(client);
}

// ---- Wi-Fi (as the station's net.c) ------------------------------------------------------------
static void on_wifi(void *arg, esp_event_base_t base, int32_t id, void *data) {
  (void)arg;
  if (base == WIFI_EVENT && (id == WIFI_EVENT_STA_START || id == WIFI_EVENT_STA_DISCONNECTED)) {
    if (id == WIFI_EVENT_STA_DISCONNECTED) {
      wifi_event_sta_disconnected_t *d = data;
      ESP_LOGW(TAG, "Wi-Fi disconnected (reason %d, RSSI %d dBm), retrying", d->reason, d->rssi);
    }
    esp_wifi_connect();
  } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
    ip_event_got_ip_t *e = data;
    ESP_LOGI(TAG, "Wi-Fi up: " IPSTR, IP2STR(&e->ip_info.ip));
  }
}

static void wifi_start(void) {
  ESP_ERROR_CHECK(esp_netif_init());
  ESP_ERROR_CHECK(esp_event_loop_create_default());
  esp_netif_t *netif = esp_netif_create_default_wifi_sta();
  esp_netif_set_hostname(netif, CONFIG_CROSSING_HOSTNAME);
  wifi_init_config_t ic = WIFI_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_wifi_init(&ic));
  esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_wifi, NULL, NULL);
  esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_wifi, NULL, NULL);
  wifi_config_t wc = {0};
  strncpy((char *)wc.sta.ssid, CONFIG_CROSSING_WIFI_SSID, sizeof wc.sta.ssid - 1);
  strncpy((char *)wc.sta.password, CONFIG_CROSSING_WIFI_PASSWORD, sizeof wc.sta.password - 1);
  wc.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
  wc.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
  wc.sta.threshold.rssi = CONFIG_CROSSING_WIFI_MIN_RSSI;
  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
  ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wc));
  ESP_ERROR_CHECK(esp_wifi_start());
  ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
}

void app_main(void) {
  esp_err_t r = nvs_flash_init();
  if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    nvs_flash_erase();
    nvs_flash_init();
  }
  ESP_LOGI(TAG, "crossing %s on %s; sensors A %d (%s) I %d (%s) B %d (%s) [-1 = MQTT]", CONFIG_CROSSING_ID,
           CONFIG_CROSSING_HOSTNAME, sensor_gpio[0], sensor_name[0], sensor_gpio[1], sensor_name[1],
           sensor_gpio[2], sensor_name[2]);
  outputs_init();
  cx_config_t c;
  cx_default_config(&c);
  c.clear_ms = CONFIG_CROSSING_CLEAR_MS;
  c.lower_ms = CONFIG_CROSSING_LOWER_MS;
  c.raise_ms = CONFIG_CROSSING_RAISE_MS;
  c.release_ms = CONFIG_CROSSING_RELEASE_S * 1000u;
  c.flashes_per_min = CONFIG_CROSSING_FLASHES_PER_MIN;
  c.failsafe_ms = CONFIG_CROSSING_FAILSAFE_S * 1000u;
  c.gate_up = CONFIG_CROSSING_GATE_UP;
  c.gate_down = CONFIG_CROSSING_GATE_DOWN;
#ifdef CONFIG_CROSSING_BELL_QUIET_DOWN
  c.bell_quiet_when_down = true;
#endif
  cx_init(&cx, &c, log_line, NULL);
  inbox = xQueueCreate(16, sizeof(msg_t));
  // 6 KB: it logs (ESP_LOGI + an MQTT enqueue needs ~2.4 KB; measured on the servo node, 5 Dec).
  xTaskCreate(crossing_task, "crossing", 6144, NULL, 5, NULL);
  if (!CONFIG_CROSSING_WIFI_SSID[0] || !CONFIG_CROSSING_MQTT_URI[0]) {
    ESP_LOGE(TAG, "set Wi-Fi and the MQTT broker in menuconfig -> crossing-node (the fail-safe will activate)");
    return;
  }
  wifi_start();
  mqtt_start();
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(60000));
    static const char *const names[] = {"crossing", "mqtt_task", "sys_evt", "main"};
    char line[128];
    int k = 0;
    for (size_t i = 0; i < sizeof names / sizeof names[0]; i++) {
      TaskHandle_t h = xTaskGetHandle(names[i]);
      if (h) k += snprintf(line + k, sizeof line - k, " %s %u", names[i], (unsigned)uxTaskGetStackHighWaterMark(h));
    }
    ESP_LOGI(TAG, "stack free:%s; heap %u (min %u)", line, (unsigned)esp_get_free_heap_size(),
             (unsigned)esp_get_minimum_free_heap_size());
  }
}
