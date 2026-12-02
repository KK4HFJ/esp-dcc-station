// app.h: what main.c, net.c and console.c share.
#pragma once
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "station.h"

#define CLIENT_CONSOLE 0           // the USB (or UART) console
#define MAX_TCP_CLIENTS 8          // clients 1..8
#define CLIENT_MQTT (MAX_TCP_CLIENTS + 1)

extern station_t g_station;
extern SemaphoreHandle_t g_station_mutex;
extern char g_crash[256];                    // "<* last reset: ... *>" after a crash, else ""    // held while a command runs, and while it answers

// Feed bytes from a client to the station (takes the mutex).
void app_feed(station_parser_t *p, int client, const char *data, int len);

// net.c
void net_start(void);                        // Wi-Fi + TCP server, if an SSID is configured
void net_send(int client, const char *text); // client 1..MAX_TCP_CLIENTS
void net_send_all(const char *text);

// mqtt_link.c
void mqtt_link_start(void);                     // after Wi-Fi; does nothing without a broker set
void mqtt_link_station_text(const char *text);  // the station said something (mutex held)
void mqtt_link_turnout_changed(int id, bool deleted);  // defined/redefined/deleted (mutex held)

// console.c
void console_start(void);
void console_send(const char *text);
