// servo-node: moves the station's SERVO turnouts (phase 5b). It subscribes to the station's
// retained turnout topics, so it needs no configuration beyond Wi-Fi, the broker and which vpins
// it owns:
//   <prefix>/turnout/<id>         C / T
//   <prefix>/turnout/<id>/servo   {"vpin":100,"closed":410,"thrown":205,"profile":2}
// and moves each servo whose vpin is its own at the profile's speed (components/servo_core: the
// logic, tested on a PC). Two ways to drive the servos (menuconfig -> servo-node):
//   - straight from ESP32 pins: LEDC at 50 Hz, 12 bits (one count = 4.88 us, as a PCA9685);
//   - PCA9685 boards on I2C, 16 servos each, as DCC-EX's vpins 100-115 and 116-131.
// It publishes <prefix>/node/<hostname>/status (online / offline, retained, Last Will) and its
// log lines on <prefix>/node/<hostname>/diag (not retained).
//
// Build from this folder: idf.py set-target esp32 && idf.py menuconfig && idf.py build flash monitor
#include <stdio.h>
#include <stdlib.h>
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
#include "sdkconfig.h"
#include "servo_core.h"
#if CONFIG_SERVO_NODE_DIRECT
#include "driver/ledc.h"
#else
#include "driver/i2c_master.h"
#endif

static const char *TAG = "servo";

#ifdef HAVE_MQTT_CA
extern const char mqtt_ca_pem_start[] asm("_binary_mqtt_ca_pem_start");
#endif

typedef struct {
  char topic[96];
  char payload[112];
} msg_t;

static servo_core_t sc;
static QueueHandle_t inbox;
static esp_mqtt_client_handle_t client;
static volatile bool connected;
static char status_topic[96], diag_topic[96];

// ---- servo outputs ---------------------------------------------------------------------------
#if CONFIG_SERVO_NODE_DIRECT
#define MAX_GPIOS 8                        // LEDC low-speed channels on a classic ESP32
static int ngpio;

static void outputs_init(void) {
  ledc_timer_config_t tc = {
      .speed_mode = LEDC_LOW_SPEED_MODE,
      .duty_resolution = LEDC_TIMER_12_BIT,
      .timer_num = LEDC_TIMER_0,
      .freq_hz = 50,                       // 20 ms frame: 4096 counts of 4.88 us
      .clk_cfg = LEDC_AUTO_CLK,
  };
  ESP_ERROR_CHECK(ledc_timer_config(&tc));
  const char *p = CONFIG_SERVO_NODE_GPIOS;
  while (*p && ngpio < MAX_GPIOS) {
    char *end;
    long g = strtol(p, &end, 10);
    if (end == p) break;
    ledc_channel_config_t cc = {
        .gpio_num = (int)g,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = (ledc_channel_t)ngpio,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,                         // no pulses until a turnout says where to go
        .hpoint = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&cc));
    ESP_LOGI(TAG, "vpin %d: GPIO %ld", CONFIG_SERVO_NODE_FIRST_VPIN + ngpio, g);
    ngpio++;
    p = end;
    while (*p == ',' || *p == ' ') p++;
  }
}

static int outputs_count(void) { return ngpio; }

static void out(void *ctx, int o, int count) {   // servo task
  (void)ctx;
  ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)o, (uint32_t)count);
  ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)o);   // takes effect at the next frame
}
#else
// PCA9685: MODE1 0x00, MODE2 0x01, LED0_ON_L 0x06 (4 registers per channel), ALL_LED_OFF_H 0xFD,
// PRE_SCALE 0xFE. Internal 25 MHz oscillator: prescale = round(25 MHz / (4096 x 50 Hz)) - 1 = 121.
static i2c_master_dev_handle_t pca[2];
static bool pca_ok[2];

static esp_err_t pca_write(int b, const uint8_t *data, size_t n) {
  return i2c_master_transmit(pca[b], data, n, 50);
}

static void outputs_init(void) {
  i2c_master_bus_config_t bc = {
      .i2c_port = -1,
      .sda_io_num = CONFIG_SERVO_NODE_I2C_SDA,
      .scl_io_num = CONFIG_SERVO_NODE_I2C_SCL,
      .clk_source = I2C_CLK_SRC_DEFAULT,
      .glitch_ignore_cnt = 7,
      .flags.enable_internal_pullup = true,   // weak; most PCA9685 boards have their own
  };
  i2c_master_bus_handle_t bus;
  ESP_ERROR_CHECK(i2c_new_master_bus(&bc, &bus));
  for (int b = 0; b < CONFIG_SERVO_NODE_PCA_BOARDS; b++) {
    uint16_t addr = (uint16_t)(CONFIG_SERVO_NODE_PCA_ADDRESS + b);
    if (i2c_master_probe(bus, addr, 50) != ESP_OK) {
      ESP_LOGE(TAG, "no PCA9685 at 0x%02x: vpins %d-%d won't move", addr, CONFIG_SERVO_NODE_FIRST_VPIN + 16 * b,
               CONFIG_SERVO_NODE_FIRST_VPIN + 16 * b + 15);
      continue;
    }
    i2c_device_config_t dc = {.dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = addr, .scl_speed_hz = 400000};
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dc, &pca[b]));
    const uint8_t sleep[] = {0x00, 0x10}, pre[] = {0xFE, 121}, wake[] = {0x00, 0x20}, mode2[] = {0x01, 0x04},
                  alloff[] = {0xFD, 0x10};
    // Prescale can only be written while asleep; wake with auto-increment (AI), totem-pole outputs,
    // every channel off until a turnout says where to go.
    if (pca_write(b, sleep, 2) == ESP_OK && pca_write(b, pre, 2) == ESP_OK && pca_write(b, wake, 2) == ESP_OK &&
        pca_write(b, mode2, 2) == ESP_OK && pca_write(b, alloff, 2) == ESP_OK) {
      vTaskDelay(pdMS_TO_TICKS(2));        // oscillator start-up (500 us)
      pca_ok[b] = true;
      ESP_LOGI(TAG, "PCA9685 at 0x%02x: vpins %d-%d", addr, CONFIG_SERVO_NODE_FIRST_VPIN + 16 * b,
               CONFIG_SERVO_NODE_FIRST_VPIN + 16 * b + 15);
    } else {
      ESP_LOGE(TAG, "PCA9685 at 0x%02x didn't take its settings", addr);
    }
  }
}

static int outputs_count(void) { return 16 * CONFIG_SERVO_NODE_PCA_BOARDS; }

static void out(void *ctx, int o, int count) {   // servo task
  (void)ctx;
  int b = o / 16, ch = o % 16;
  if (!pca_ok[b]) return;
  // ON at count 0, OFF at `count`; count 0 = the channel's full-off bit (bit 4 of LEDn_OFF_H).
  uint8_t d[5] = {(uint8_t)(0x06 + 4 * ch), 0, 0, (uint8_t)(count & 0xff), (uint8_t)(count ? (count >> 8) & 0x0f : 0x10)};
  if (pca_write(b, d, sizeof d) != ESP_OK) ESP_LOGW(TAG, "PCA9685 %d channel %d: I2C write failed", b, ch);
}
#endif

// ---- servo_core callbacks and task -------------------------------------------------------------
static void log_line(void *ctx, const char *line) {      // servo task
  (void)ctx;
  ESP_LOGI(TAG, "%s", line);
  if (connected) esp_mqtt_client_enqueue(client, diag_topic, line, 0, 0, 0, true);
}

// One frame (20 ms) at a time: apply what MQTT delivered, then move the servos. Only this task
// touches servo_core and the outputs.
static void servo_task(void *arg) {
  (void)arg;
  TickType_t wake = xTaskGetTickCount();
  msg_t m;
  for (;;) {
    while (xQueueReceive(inbox, &m, 0) == pdTRUE) sc_message(&sc, m.topic, m.payload);
    sc_tick(&sc, SC_FRAME_MS);
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(SC_FRAME_MS));
  }
}

// ---- MQTT ----------------------------------------------------------------------------------
static void on_mqtt(void *arg, esp_event_base_t base, int32_t id, void *data) {
  (void)arg; (void)base;
  esp_mqtt_event_handle_t e = data;
  char t[96];
  switch ((esp_mqtt_event_id_t)id) {
    case MQTT_EVENT_CONNECTED:
      ESP_LOGI(TAG, "connected to %s", CONFIG_SERVO_NODE_MQTT_URI);
      connected = true;
      // The retained topics arrive at once: every SERVO turnout's settings and state.
      snprintf(t, sizeof t, "%s/turnout/+", CONFIG_SERVO_NODE_MQTT_PREFIX);
      esp_mqtt_client_subscribe(client, t, 1);
      snprintf(t, sizeof t, "%s/turnout/+/servo", CONFIG_SERVO_NODE_MQTT_PREFIX);
      esp_mqtt_client_subscribe(client, t, 1);
      esp_mqtt_client_enqueue(client, status_topic, "online", 0, 1, 1, true);
      break;
    case MQTT_EVENT_DISCONNECTED:
      if (connected) ESP_LOGW(TAG, "MQTT disconnected; retrying");
      connected = false;
      break;
    case MQTT_EVENT_DATA: {
      msg_t m;
      if (e->total_data_len != e->data_len || e->topic_len >= (int)sizeof m.topic || e->data_len >= (int)sizeof m.payload)
        break;                             // nothing of ours is that long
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
  snprintf(status_topic, sizeof status_topic, "%s/node/%s/status", CONFIG_SERVO_NODE_MQTT_PREFIX, CONFIG_SERVO_NODE_HOSTNAME);
  snprintf(diag_topic, sizeof diag_topic, "%s/node/%s/diag", CONFIG_SERVO_NODE_MQTT_PREFIX, CONFIG_SERVO_NODE_HOSTNAME);
  esp_mqtt_client_config_t cfg = {
      .broker.address.uri = CONFIG_SERVO_NODE_MQTT_URI,
#ifdef HAVE_MQTT_CA
      .broker.verification.certificate = mqtt_ca_pem_start,
#ifdef CONFIG_SERVO_NODE_MQTT_SKIP_CN_CHECK
      .broker.verification.skip_cert_common_name_check = true,
#endif
#endif
      .credentials.username = CONFIG_SERVO_NODE_MQTT_USER[0] ? CONFIG_SERVO_NODE_MQTT_USER : NULL,
      .credentials.authentication.password = CONFIG_SERVO_NODE_MQTT_PASSWORD[0] ? CONFIG_SERVO_NODE_MQTT_PASSWORD : NULL,
      .credentials.client_id = CONFIG_SERVO_NODE_HOSTNAME,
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
  esp_netif_set_hostname(netif, CONFIG_SERVO_NODE_HOSTNAME);
  wifi_init_config_t ic = WIFI_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_wifi_init(&ic));
  esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_wifi, NULL, NULL);
  esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_wifi, NULL, NULL);
  wifi_config_t wc = {0};
  strncpy((char *)wc.sta.ssid, CONFIG_SERVO_NODE_WIFI_SSID, sizeof wc.sta.ssid - 1);
  strncpy((char *)wc.sta.password, CONFIG_SERVO_NODE_WIFI_PASSWORD, sizeof wc.sta.password - 1);
  wc.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
  wc.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
  wc.sta.threshold.rssi = CONFIG_SERVO_NODE_WIFI_MIN_RSSI;
  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
  ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wc));
  ESP_ERROR_CHECK(esp_wifi_start());
  ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
}

void app_main(void) {
  esp_err_t r = nvs_flash_init();          // Wi-Fi keeps its calibration here
  if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    nvs_flash_erase();
    nvs_flash_init();
  }
  ESP_LOGI(TAG, "servo-node %s: vpins from %d", CONFIG_SERVO_NODE_HOSTNAME, CONFIG_SERVO_NODE_FIRST_VPIN);
  outputs_init();
  sc_init(&sc, CONFIG_SERVO_NODE_MQTT_PREFIX, CONFIG_SERVO_NODE_FIRST_VPIN, outputs_count(), CONFIG_SERVO_NODE_OFF_AFTER_MS,
          CONFIG_SERVO_NODE_MIN_COUNT, CONFIG_SERVO_NODE_MAX_COUNT, out, log_line, NULL);
  inbox = xQueueCreate(48, sizeof(msg_t));   // a reconnect delivers two retained topics per turnout
  // 6 KB: the bench (5 Dec) measured 2400 bytes used at the deepest (a log line: ESP_LOGI's vfprintf
  // plus esp_mqtt_client_enqueue), leaving 1696 of 4096. Size for the rare path, as on the station.
  xTaskCreate(servo_task, "servo", 6144, NULL, 5, NULL);
  if (!CONFIG_SERVO_NODE_WIFI_SSID[0] || !CONFIG_SERVO_NODE_MQTT_URI[0]) {
    ESP_LOGE(TAG, "set Wi-Fi and the MQTT broker in menuconfig -> servo-node");
    return;
  }
  wifi_start();
  mqtt_start();
  // Every 60 s: the lowest free stack since boot for each task, in bytes, and the heap.
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(60000));
    static const char *const names[] = {"servo", "mqtt_task", "sys_evt", "main"};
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
