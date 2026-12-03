// store.c: turnouts, their states and the roster in NVS (phase 5).
//
// As in DCC-EX, <E> saves the turnout definitions (and here the roster too) and <e> erases
// them; once saved, thrown/closed states are saved 2 s after the last change. The station
// (plain C) decides what and when (station_take_save); this task writes it, at low priority
// and outside the station mutex, so a flash write never holds up a command.
//
// While a flash write runs, code in flash stops: the RMT interrupt (the DCC signal) is
// IRAM-safe and keeps going, but the 1 ms tracks task pauses, so a save waits while a
// programming-track operation is timing an ACK. The DRV8874's own current limit and FLT
// cover a short in those few milliseconds.
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "app.h"
#include "store.h"

static const char *TAG = "store";
#define NS "layout"

static uint8_t tbuf[4 + sizeof(station_turnout_t) * STATION_MAX_TURNOUTS];
static uint8_t sbuf[4 + 8 * STATION_MAX_TURNOUTS];
static uint8_t rbuf[4 + sizeof(station_roster_t) * STATION_MAX_ROSTER];

static size_t get(nvs_handle_t h, const char *key, uint8_t *buf, size_t n) {
  size_t len = n;
  return nvs_get_blob(h, key, buf, &len) == ESP_OK ? len : 0;
}

void store_load(void) {                            // at boot, before anything else uses the station
  nvs_handle_t h;
  if (nvs_open(NS, NVS_READONLY, &h) != ESP_OK) {
    ESP_LOGI(TAG, "nothing saved: the demo turnouts and roster (<E> saves what's defined)");
    return;
  }
  size_t n = get(h, "turnouts", tbuf, sizeof tbuf);
  if (n && station_load_turnouts(&g_station, tbuf, n)) {
    n = get(h, "states", sbuf, sizeof sbuf);
    if (n) station_load_states(&g_station, sbuf, n);
    ESP_LOGI(TAG, "%d turnouts from NVS", g_station.nturnouts);
  } else if (n) {
    ESP_LOGW(TAG, "saved turnouts are from another version: ignored (send <E> to save the current ones)");
  } else {
    ESP_LOGI(TAG, "no saved turnouts: the %d demo turnouts (<E> saves what's defined)", g_station.nturnouts);
  }
  n = get(h, "roster", rbuf, sizeof rbuf);
  if (n && station_load_roster(&g_station, rbuf, n)) ESP_LOGI(TAG, "%d roster entries from NVS", g_station.nroster);
  nvs_close(h);
}

static void store_task(void *arg) {
  (void)arg;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(250));
    size_t tl = 0, sl = 0, rl = 0;
    xSemaphoreTake(g_station_mutex, portMAX_DELAY);
    uint8_t m = prog_busy(&g_station.prog) ? 0 : station_take_save(&g_station, (uint32_t)(esp_timer_get_time() / 1000));
    if (m & STATION_SAVE_TURNOUTS) tl = station_pack_turnouts(&g_station, tbuf, sizeof tbuf);
    if (m & STATION_SAVE_STATES) sl = station_pack_states(&g_station, sbuf, sizeof sbuf);
    if (m & STATION_SAVE_ROSTER) rl = station_pack_roster(&g_station, rbuf, sizeof rbuf);
    xSemaphoreGive(g_station_mutex);
    if (!m) continue;

    nvs_handle_t h;
    if (nvs_open(NS, NVS_READWRITE, &h) != ESP_OK) { ESP_LOGE(TAG, "can't open NVS"); continue; }
    int64_t t0 = esp_timer_get_time();
    esp_err_t e = ESP_OK;
    if (m & STATION_ERASE) {
      nvs_erase_key(h, "turnouts");
      nvs_erase_key(h, "states");
    }
    if (tl) e = nvs_set_blob(h, "turnouts", tbuf, tl);
    if (sl && e == ESP_OK) e = nvs_set_blob(h, "states", sbuf, sl);
    if (rl && e == ESP_OK) e = nvs_set_blob(h, "roster", rbuf, rl);
    if (e == ESP_OK) e = nvs_commit(h);
    nvs_close(h);
    if (e != ESP_OK) ESP_LOGE(TAG, "save failed: %s", esp_err_to_name(e));
    else ESP_LOGI(TAG, "%s%s%s%s(%lld ms)", m & STATION_ERASE ? "erased turnouts " : "", tl ? "saved turnouts " : "",
                  sl ? "states " : "", rl ? "roster " : "", (long long)((esp_timer_get_time() - t0) / 1000));
  }
}

void store_start(void) { xTaskCreate(store_task, "store", 4096, NULL, 2, NULL); }
