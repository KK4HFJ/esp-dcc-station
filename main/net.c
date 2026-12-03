// net.c: Wi-Fi (station mode) and the TCP server that speaks the DCC-EX protocol on port
// 2560, as a DCC-EX station's Wi-Fi does. Up to 8 clients; every change is broadcast to all.
#include <string.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>
#include <errno.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_log.h"
#include "lwip/sockets.h"
#include "sdkconfig.h"
#include "app.h"

static const char *TAG = "net";
static int fds[MAX_TCP_CLIENTS + 1];           // [1..MAX] = client sockets, -1 = free
static station_parser_t parsers[MAX_TCP_CLIENTS + 1];

static void on_wifi(void *arg, esp_event_base_t base, int32_t id, void *data) {
  (void)arg;
  if (base == WIFI_EVENT && (id == WIFI_EVENT_STA_START || id == WIFI_EVENT_STA_DISCONNECTED)) {
    if (id == WIFI_EVENT_STA_DISCONNECTED) {
      wifi_event_sta_disconnected_t *d = data;     // reason: esp_wifi_types.h (8 = left, 200 = beacon timeout, ...)
      ESP_LOGW(TAG, "Wi-Fi disconnected (reason %d, RSSI %d dBm), retrying", d->reason, d->rssi);
    }
    esp_wifi_connect();
  } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
    ip_event_got_ip_t *e = data;
    ESP_LOGI(TAG, "Wi-Fi up: " IPSTR ", DCC-EX protocol on port %d", IP2STR(&e->ip_info.ip), CONFIG_STATION_TCP_PORT);
  }
}

// Called with the station mutex held (from inside a command).
void net_send(int client, const char *text) {
  if (client < 1 || client > MAX_TCP_CLIENTS || fds[client] < 0) return;
  if (send(fds[client], text, strlen(text), 0) < 0) {
    ESP_LOGW(TAG, "client %d: send failed, dropping it", client);
    shutdown(fds[client], SHUT_RDWR);           // the server loop sees it close and frees the slot
  }
}

void net_send_all(const char *text) {
  for (int i = 1; i <= MAX_TCP_CLIENTS; i++) if (fds[i] >= 0) net_send(i, text);
}

static void server_task(void *arg) {
  (void)arg;
  int ls = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
  int yes = 1;
  setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof yes);
  struct sockaddr_in addr = {.sin_family = AF_INET, .sin_port = htons(CONFIG_STATION_TCP_PORT), .sin_addr.s_addr = htonl(INADDR_ANY)};
  if (bind(ls, (struct sockaddr *)&addr, sizeof addr) < 0 || listen(ls, 4) < 0) {
    ESP_LOGE(TAG, "can't listen on port %d (errno %d)", CONFIG_STATION_TCP_PORT, errno);
    vTaskDelete(NULL);
  }
  for (;;) {
    fd_set rd;
    FD_ZERO(&rd);
    FD_SET(ls, &rd);
    int maxfd = ls;
    for (int i = 1; i <= MAX_TCP_CLIENTS; i++)
      if (fds[i] >= 0) { FD_SET(fds[i], &rd); if (fds[i] > maxfd) maxfd = fds[i]; }
    if (select(maxfd + 1, &rd, NULL, NULL, NULL) <= 0) continue;

    if (FD_ISSET(ls, &rd)) {
      int c = accept(ls, NULL, NULL);
      int slot = 0;
      for (int i = 1; i <= MAX_TCP_CLIENTS && !slot; i++) if (fds[i] < 0) slot = i;
      if (c >= 0 && slot) {
        struct timeval tv = {.tv_sec = 2};       // a client that stops reading can't hold everyone up
        setsockopt(c, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
        setsockopt(c, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof yes);
        memset(&parsers[slot], 0, sizeof parsers[slot]);
        xSemaphoreTake(g_station_mutex, portMAX_DELAY);
        fds[slot] = c;
        xSemaphoreGive(g_station_mutex);
        ESP_LOGI(TAG, "client %d connected", slot);
      } else if (c >= 0) {
        ESP_LOGW(TAG, "too many clients");
        close(c);
      }
    }
    for (int i = 1; i <= MAX_TCP_CLIENTS; i++) {
      if (fds[i] < 0 || !FD_ISSET(fds[i], &rd)) continue;
      char buf[256];
      int n = recv(fds[i], buf, sizeof buf, 0);
      if (n <= 0) {
        xSemaphoreTake(g_station_mutex, portMAX_DELAY);
        close(fds[i]);
        fds[i] = -1;
        xSemaphoreGive(g_station_mutex);
        ESP_LOGI(TAG, "client %d left", i);
        continue;
      }
      app_feed(&parsers[i], i, buf, n);
    }
  }
}

void net_start(void) {
  for (int i = 0; i <= MAX_TCP_CLIENTS; i++) fds[i] = -1;
  if (!CONFIG_STATION_WIFI_SSID[0]) {
    ESP_LOGW(TAG, "no Wi-Fi network set (idf.py menuconfig -> esp-dcc-station): USB console only");
    return;
  }
  ESP_ERROR_CHECK(esp_netif_init());
  ESP_ERROR_CHECK(esp_event_loop_create_default());
  esp_netif_t *netif = esp_netif_create_default_wifi_sta();
  esp_netif_set_hostname(netif, CONFIG_STATION_HOSTNAME);
  wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_wifi_init(&cfg));
  esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_wifi, NULL, NULL);
  esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_wifi, NULL, NULL);
  wifi_config_t wc = {0};
  strncpy((char *)wc.sta.ssid, CONFIG_STATION_WIFI_SSID, sizeof wc.sta.ssid - 1);
  strncpy((char *)wc.sta.password, CONFIG_STATION_WIFI_PASSWORD, sizeof wc.sta.password - 1);
  // With several access points (or mesh nodes) on one SSID, scan every channel and join the
  // strongest, not the first one found (the default fast scan).
  wc.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
  wc.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
  // Never join an AP weaker than this (menuconfig; -127 = off): keep retrying for a strong one.
  wc.sta.threshold.rssi = CONFIG_STATION_WIFI_MIN_RSSI;
  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
  ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wc));
  ESP_ERROR_CHECK(esp_wifi_start());
  // The default power save (MIN_MODEM) misses beacons and frames on a weak link; the station runs
  // from a wall supply, so the ~100 mA it saves doesn't matter.
  ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
  xTaskCreate(server_task, "dccex_tcp", 6144, NULL, 5, NULL);
}
