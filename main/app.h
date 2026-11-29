// app.h: what main.c, net.c and console.c share.
#pragma once
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "station.h"

#define CLIENT_CONSOLE 0           // the USB (or UART) console
#define MAX_TCP_CLIENTS 8          // clients 1..8

extern station_t g_station;
extern SemaphoreHandle_t g_station_mutex;    // held while a command runs, and while it answers

// Feed bytes from a client to the station (takes the mutex).
void app_feed(station_parser_t *p, int client, const char *data, int len);

// net.c
void net_start(void);                        // Wi-Fi + TCP server, if an SSID is configured
void net_send(int client, const char *text); // client 1..MAX_TCP_CLIENTS
void net_send_all(const char *text);

// console.c
void console_start(void);
void console_send(const char *text);
