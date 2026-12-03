// console.c: the DCC-EX protocol on the USB console (or the UART console), like a DCC-EX
// station's USB port. Anything outside <...> is ignored, so log lines and typing are harmless.
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include "app.h"
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#elif CONFIG_ESP_CONSOLE_UART
#include "driver/uart.h"
#include "driver/uart_vfs.h"
#endif

void console_send(const char *text) {
  fputs(text, stdout);
  fflush(stdout);
}

static void console_task(void *arg) {
  (void)arg;
  static station_parser_t parser;
  for (;;) {
    int ch = fgetc(stdin);
    if (ch == EOF) { vTaskDelay(pdMS_TO_TICKS(10)); continue; }
    char c = (char)ch;
    app_feed(&parser, CLIENT_CONSOLE, &c, 1);
  }
}

void console_start(void) {
  // Blocking reads from the console need its driver installed.
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
  usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
  usb_serial_jtag_driver_install(&cfg);
  usb_serial_jtag_vfs_use_driver();
#elif CONFIG_ESP_CONSOLE_UART
  uart_driver_install(CONFIG_ESP_CONSOLE_UART_NUM, 256, 0, 0, NULL, 0);
  uart_vfs_dev_use_driver(CONFIG_ESP_CONSOLE_UART_NUM);
#endif
  setvbuf(stdin, NULL, _IONBF, 0);
  xTaskCreate(console_task, "console", 6144, NULL, 5, NULL);   // 4 KB left 712 B free (5a bench)
}
