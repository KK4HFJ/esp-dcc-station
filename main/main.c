// esp-dcc-station: a DCC command station that speaks the DCC-EX protocol and MQTT.
//
// The DCC signal comes out on DCC_MAIN_GPIO (3.3 V logic). Two track outputs (A, B), each a
// DRV8874 H-bridge, carry it (MAIN) or a DC cab's PWM (DC): see tracks_hw.c. Commands
// arrive on the USB console and, with Wi-Fi set in menuconfig, on TCP port 2560, exactly as
// a DCC-EX station's would: the PanelWorks desk panel, JMRI or Engine Driver can drive it.
// With a broker set, it also publishes the layout/... topics of dccex_mqtt_bridge.py and
// takes their /set commands, so ESP32 nodes follow it directly.
//
// <D LOOPBACK> reads the signal back on LOOPBACK_IN_GPIO (jumper the two pins) and checks
// every bit; it also runs once at boot. <D STATS> shows what the scheduler has been sending.
//
// Programming track (phase 4b): service-mode packets come out on DCC_PROG_GPIO (a second RMT
// channel); an output in PROG mode carries them. <R>, <W>, <V>, <B> as DCC-EX; <D PROG> shows the
// ACK detection.
//
// Turnouts and accessories (phase 5): DCC-EX's <T ...> forms (DCC, SERVO, VPIN), <a ...>, and
// <E>/<e> to save/erase them in NVS (store.c); <D ROSTER ...> edits the roster.
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_attr.h"
#include "nvs_flash.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_core_dump.h"
#include "sdkconfig.h"
#include "board.h"
#include "app.h"
#include "dcc_stream.h"
#include "dcc_decode.h"
#include "dcc_rmt.h"
#include "scheduler.h"
#include "tracks_hw.h"
#include "store.h"

static const char *TAG = "station";

#if CONFIG_IDF_TARGET_ESP32S3
#define BOARD_NAME "ESP32-S3"
#else
#define BOARD_NAME "ESP32"
#endif

station_t g_station;
SemaphoreHandle_t g_station_mutex;
static scheduler_t sched;
static dcc_stream_t stream, prog_stream;

// ---- the scheduler is read from the RMT interrupt: a spinlock guards it -----------------
static portMUX_TYPE sched_mux = portMUX_INITIALIZER_UNLOCKED;
static void IRAM_ATTR sched_lock(void) { portENTER_CRITICAL_SAFE(&sched_mux); }
static void IRAM_ATTR sched_unlock(void) { portEXIT_CRITICAL_SAFE(&sched_mux); }
static portMUX_TYPE prog_mux = portMUX_INITIALIZER_UNLOCKED;
static void IRAM_ATTR prog_lock(void) { portENTER_CRITICAL_SAFE(&prog_mux); }
static void IRAM_ATTR prog_unlock(void) { portEXIT_CRITICAL_SAFE(&prog_mux); }

// ---- where the station's answers go ------------------------------------------------------
static void io_reply(void *ctx, int client, const char *text) {
  (void)ctx;
  if (client == CLIENT_CONSOLE) console_send(text);
  else if (client == CLIENT_MQTT) mqtt_link_station_text(text);
  else net_send(client, text);
}

static void io_broadcast(void *ctx, const char *text) {
  (void)ctx;
  console_send(text);
  net_send_all(text);
  mqtt_link_station_text(text);
}

static void io_power(void *ctx, bool main_on, bool prog_on) {
  (void)ctx;
  // The outputs follow g_station.tracks by themselves (tracks_hw.c); this is just the log.
  ESP_LOGI(TAG, "track power: A %s, B %s (MAIN %s, PROG %s)", g_station.tracks.t[0].on ? "on" : "off",
           g_station.tracks.t[1].on ? "on" : "off", main_on ? "on" : "off", prog_on ? "on" : "off");
}

static void io_tracks_changed(void *ctx) { (void)ctx; tracks_hw_save(); }
static void io_turnout_changed(void *ctx, int id, bool deleted) { (void)ctx; mqtt_link_turnout_changed(id, deleted); }

// ---- loopback self-test ----------------------------------------------------------------
static volatile uint32_t loop_packets;
static void IRAM_ATTR on_loop_packet(void *ctx, const dcc_packet_t *p) { (void)ctx; (void)p; loop_packets++; }

// Runs the test and writes the result to `client` as DCC-EX diagnostic lines <* ... *>.
static void self_test(int client) {
  static dcc_decoder_t d;
  char line[160];
  loop_packets = 0;
  dcc_decode_init(&d, on_loop_packet, NULL);
  esp_err_t err = dcc_rmt_loopback(LOOPBACK_IN_GPIO, 3000, &d, RX_MEM_SYMBOLS);
  bool timing = d.one_lo >= 55 && d.one_hi <= 61 && d.zero_lo >= 97 && d.zero_hi <= 103;
  bool clean = d.bad_halves == 0 && d.checksum_errors == 0 && d.framing_errors == 0;
  bool pass = err == ESP_OK && d.packets_ok > 0 && timing && clean;
  if (d.packets_ok == 0) {
    snprintf(line, sizeof line, "<* LOOPBACK: nothing received on GPIO %d - jumper it to GPIO %d *>\n", LOOPBACK_IN_GPIO, DCC_MAIN_GPIO);
  } else {
    snprintf(line, sizeof line,
             "<* LOOPBACK %s: %lu packets, '1' %u..%u us, '0' %u..%u us, bad %lu, checksum %lu, framing %lu *>\n",
             pass ? "PASS" : "FAIL", (unsigned long)d.packets_ok, d.one_lo, d.one_hi, d.zero_lo, d.zero_hi,
             (unsigned long)d.bad_halves, (unsigned long)d.checksum_errors, (unsigned long)d.framing_errors);
  }
  io_reply(NULL, client, line);
}

static bool io_diag(void *ctx, int client, const char *args) {
  (void)ctx;
  char line[160];
  if (!strcmp(args, "LOOPBACK")) { self_test(client); return true; }
  if (!strcmp(args, "TRACKS")) { tracks_hw_diag(client); return true; }
  if (!strcmp(args, "STATS")) {
    snprintf(line, sizeof line, "<* packets %lu: commands %lu, refresh %lu, idle %lu *>\n",
             (unsigned long)sched.sent, (unsigned long)sched.sent_queued,
             (unsigned long)sched.sent_refresh, (unsigned long)sched.sent_idle);
    io_reply(NULL, client, line);
    for (int k = 0; k < 2; k++) {
      dcc_rmt_isr_stats_t r;
      if (!dcc_rmt_isr_stats(k, &r, false)) continue;
      snprintf(line, sizeof line, "<* RMT %s: %lu encoder calls, longest %lu us, longest gap %lu us *>\n",
               k ? "PROG" : "MAIN", (unsigned long)r.calls, (unsigned long)r.max_us, (unsigned long)r.max_gap_us);
      io_reply(NULL, client, line);
    }
    if (g_crash[0]) { io_reply(NULL, client, g_crash); io_reply(NULL, client, "\n"); }
    return true;
  }
  return false;
}

// After a crash reset: the core dump's summary (it stays in flash for `idf.py coredump-info`),
// on the console now and on MQTT cs/diag once connected, so a crash is seen without a PC.
char g_crash[256];

static void crash_summary(void) {
  esp_reset_reason_t r = esp_reset_reason();
  const char *why = r == ESP_RST_PANIC ? "panic" : r == ESP_RST_INT_WDT ? "interrupt watchdog" :
                    r == ESP_RST_TASK_WDT ? "task watchdog" : r == ESP_RST_WDT ? "watchdog" :
                    r == ESP_RST_BROWNOUT ? "brownout" : NULL;
  if (!why) return;
  int n = snprintf(g_crash, sizeof g_crash, "<* last reset: %s", why);
  esp_core_dump_summary_t *sm = malloc(sizeof *sm);
  if (sm && r != ESP_RST_BROWNOUT && esp_core_dump_get_summary(sm) == ESP_OK) {
    n += snprintf(g_crash + n, sizeof g_crash - n, "; core dump: task %s, PC 0x%08lx, cause %lu, bt",
                  sm->exc_task, (unsigned long)sm->exc_pc, (unsigned long)sm->ex_info.exc_cause);
    for (uint32_t i = 0; i < sm->exc_bt_info.depth && i < 8 && n < (int)sizeof g_crash - 16; i++)
      n += snprintf(g_crash + n, sizeof g_crash - n, " 0x%08lx", (unsigned long)sm->exc_bt_info.bt[i]);
  }
  free(sm);
  if (n < (int)sizeof g_crash - 4) snprintf(g_crash + n, sizeof g_crash - n, " *>");
  ESP_LOGW(TAG, "%s", g_crash);
}

// A line on the console every 60 s, so a log shows whether the station was alive (and on which
// access point) through a network outage.
static void heartbeat_task(void *arg) {
  (void)arg;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(60000));
    wifi_ap_record_t ap;
    char wifi[64] = "Wi-Fi not associated";
    if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK)
      snprintf(wifi, sizeof wifi, "Wi-Fi %d dBm ch %u AP %02x:%02x:%02x:%02x:%02x:%02x", ap.rssi, ap.primary,
               ap.bssid[0], ap.bssid[1], ap.bssid[2], ap.bssid[3], ap.bssid[4], ap.bssid[5]);
    dcc_rmt_isr_stats_t m = {0}, p = {0};
    dcc_rmt_isr_stats(0, &m, true);
    dcc_rmt_isr_stats(1, &p, true);
    ESP_LOGI(TAG, "alive: up %lu s, heap %u free (min %u), %s, A %s%s, B %s%s, rmt isr max %lu/%lu us gap %lu/%lu us",
             (unsigned long)(esp_timer_get_time() / 1000000), (unsigned)esp_get_free_heap_size(),
             (unsigned)esp_get_minimum_free_heap_size(), wifi,
             g_station.tracks.t[0].on ? "on" : "off", g_station.tracks.t[0].tripped ? " TRIPPED" : "",
             g_station.tracks.t[1].on ? "on" : "off", g_station.tracks.t[1].tripped ? " TRIPPED" : "",
             (unsigned long)m.win_us, (unsigned long)p.win_us, (unsigned long)m.win_gap_us, (unsigned long)p.win_gap_us);
    // Each task's lowest free stack since boot, in bytes (a stack overflow killed board B on 2 Dec).
    static const char *const names[] = {"mqtt_current", "mqtt_task", "dccex_tcp", "console", "tracks", "store",
                                        "heartbeat", "sys_evt"};
    char stacks[200];
    int k = 0;
    for (size_t i = 0; i < sizeof names / sizeof names[0] && k < (int)sizeof stacks - 24; i++) {
      TaskHandle_t h = xTaskGetHandle(names[i]);
      if (h) k += snprintf(stacks + k, sizeof stacks - k, " %s %u", names[i], (unsigned)uxTaskGetStackHighWaterMark(h));
    }
    ESP_LOGI(TAG, "stack free:%s", stacks);
  }
}

void app_feed(station_parser_t *p, int client, const char *data, int len) {
  xSemaphoreTake(g_station_mutex, portMAX_DELAY);
  station_feed(&g_station, p, client, data, len);
  xSemaphoreGive(g_station_mutex);
}

void app_main(void) {
  crash_summary();
  esp_err_t r = nvs_flash_init();
  if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    nvs_flash_erase();
    nvs_flash_init();
  }
  g_station_mutex = xSemaphoreCreateMutex();

  scheduler_init(&sched);
  scheduler_set_lock(sched_lock, sched_unlock);
  station_io_t io = {io_reply, io_broadcast, io_power, io_diag, NULL, io_tracks_changed, io_turnout_changed};
  station_init(&g_station, &sched, &io, BOARD_NAME);
  prog_set_lock(prog_lock, prog_unlock);
  g_station.prog.ack_ma = CONFIG_STATION_ACK_MA;
  tracks_hw_load();
  store_load();

  // Wi-Fi first: it writes calibration data to flash as it starts.
  net_start();

  dcc_stream_init(&stream, scheduler_next, &sched);
  ESP_ERROR_CHECK(dcc_rmt_start(DCC_MAIN_GPIO, &stream, TX_MEM_SYMBOLS));
  dcc_stream_init(&prog_stream, prog_next, &g_station.prog);
  ESP_ERROR_CHECK(dcc_rmt_start(DCC_PROG_GPIO, &prog_stream, TX_MEM_SYMBOLS));
  tracks_hw_start();
  ESP_LOGI(TAG, "esp-dcc-station: DCC on GPIO %d, PROG on GPIO %d (ACK pin %d); DCC-EX protocol on this console",
           DCC_MAIN_GPIO, DCC_PROG_GPIO, PROG_ACK_GPIO);

  console_start();
  mqtt_link_start();
  xTaskCreate(heartbeat_task, "heartbeat", 4096, NULL, 2, NULL);
  store_start();

  vTaskDelay(pdMS_TO_TICKS(1000));
  xSemaphoreTake(g_station_mutex, portMAX_DELAY);
  self_test(CLIENT_CONSOLE);
  xSemaphoreGive(g_station_mutex);
}
