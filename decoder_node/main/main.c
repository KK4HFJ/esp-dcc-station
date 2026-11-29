// dcc-decoder-node: a logic-level DCC loco decoder on a classic ESP32 (relay1).
//
// The station's DCC output (3.3 V logic) goes straight to DCC_IN, with the grounds joined: no
// booster, no track. Every edge is timestamped in an interrupt; the time between edges is a
// half-bit, which dcc_decode turns into packets and loco_decoder into speed, direction and
// functions for our address. A ULN2003 + 28BYJ-48 stepper stands in for the motor (speed step
// -> step rate, with momentum) and LEDs show F0 and F1.
//
// Wiring (defaults, change in menuconfig):
//   station GPIO 10 (S3) -> GPIO 19 here, and GND -> GND
//   ULN2003 IN1-IN4 -> GPIO 13, 14, 27, 33; ULN2003 + -> 5V (VIN), - -> GND
//   F0 LED: GPIO 2 (the DevKit's blue LED); F1 LED: GPIO 23 (with a resistor)
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "sdkconfig.h"
#include "dcc_decode.h"
#include "loco_decoder.h"

static const char *TAG = "decoder";

// ---- signal in: edge timestamps -> half-bits -> packets ---------------------------------
static dcc_decoder_t dec;
static QueueHandle_t packets;
static volatile int64_t last_edge;

static void IRAM_ATTR on_packet(void *ctx, const dcc_packet_t *p) {
  (void)ctx;
  BaseType_t woke = pdFALSE;
  xQueueSendFromISR(packets, p, &woke);
  if (woke) portYIELD_FROM_ISR();
}

static void IRAM_ATTR on_edge(void *arg) {
  (void)arg;
  int64_t now = esp_timer_get_time();
  uint32_t us = (uint32_t)(now - last_edge);
  last_edge = now;
  dcc_decode_half(&dec, us);
}

// ---- the "motor": a 28BYJ-48 through a ULN2003, half-stepping -----------------------------
static const int coil[4] = {CONFIG_DECODER_STEPPER_IN1, CONFIG_DECODER_STEPPER_IN2,
                            CONFIG_DECODER_STEPPER_IN3, CONFIG_DECODER_STEPPER_IN4};
static const uint8_t half_step[8] = {0x1, 0x3, 0x2, 0x6, 0x4, 0xC, 0x8, 0x9};   // IN1..IN4 bits
static volatile float target_rate;      // half-steps per second, + forward, - reverse
static float rate, acc;
static int phase;
static bool coils_on;

#define TICK_US 1000                     // the motor runs on a 1 kHz timer
#define ACCEL 1500.0f                    // half-steps/s per second: "momentum"

static void coils(uint8_t bits) {
  for (int i = 0; i < 4; i++) gpio_set_level(coil[i], (bits >> i) & 1);
}

static void motor_tick(void *arg) {
  (void)arg;
  float t = target_rate, dv = ACCEL * TICK_US / 1e6f;
  rate = t > rate ? (rate + dv > t ? t : rate + dv) : (rate - dv < t ? t : rate - dv);
  if (rate == 0) {
    if (coils_on) { coils(0); coils_on = false; }       // the gearbox holds it; keep it cool
    acc = 0;
    return;
  }
  acc += (rate > 0 ? rate : -rate) * TICK_US / 1e6f;
  while (acc >= 1) {
    acc -= 1;
    phase = (phase + (rate > 0 ? 1 : 7)) & 7;
    coils(half_step[phase]);
    coils_on = true;
  }
}

static void led(int gpio, bool on) { if (gpio >= 0) gpio_set_level(gpio, on); }

static void apply(const loco_decoder_t *d) {
  float r = d->estop ? 0 : (float)d->speed * CONFIG_DECODER_MAX_RATE / 126.0f;
  target_rate = d->forward ? r : -r;
  if (d->estop) rate = 0;                                  // an emergency stop has no momentum
  led(CONFIG_DECODER_F0_GPIO, d->fmap & 1);
  led(CONFIG_DECODER_F1_GPIO, (d->fmap >> 1) & 1);
}

void app_main(void) {
  // outputs
  for (int i = 0; i < 4; i++) { gpio_reset_pin(coil[i]); gpio_set_direction(coil[i], GPIO_MODE_OUTPUT); }
  coils(0);
  int leds[2] = {CONFIG_DECODER_F0_GPIO, CONFIG_DECODER_F1_GPIO};
  for (int i = 0; i < 2; i++)
    if (leds[i] >= 0) { gpio_reset_pin(leds[i]); gpio_set_direction(leds[i], GPIO_MODE_OUTPUT); gpio_set_level(leds[i], 0); }

  // motor timer
  const esp_timer_create_args_t targs = {.callback = motor_tick, .name = "motor"};
  esp_timer_handle_t timer;
  ESP_ERROR_CHECK(esp_timer_create(&targs, &timer));
  ESP_ERROR_CHECK(esp_timer_start_periodic(timer, TICK_US));

  // signal in
  packets = xQueueCreate(32, sizeof(dcc_packet_t));
  dcc_decode_init(&dec, on_packet, NULL);
  gpio_config_t in = {.pin_bit_mask = 1ULL << CONFIG_DECODER_DCC_IN_GPIO, .mode = GPIO_MODE_INPUT,
                      .pull_down_en = GPIO_PULLDOWN_ENABLE, .intr_type = GPIO_INTR_ANYEDGE};
  ESP_ERROR_CHECK(gpio_config(&in));
  ESP_ERROR_CHECK(gpio_install_isr_service(ESP_INTR_FLAG_IRAM | ESP_INTR_FLAG_LEVEL3));
  last_edge = esp_timer_get_time();
  ESP_ERROR_CHECK(gpio_isr_handler_add(CONFIG_DECODER_DCC_IN_GPIO, on_edge, NULL));

  static loco_decoder_t loco;
  loco_decoder_init(&loco, CONFIG_DECODER_ADDRESS);
  ESP_LOGI(TAG, "DCC decoder, address %d: DCC in on GPIO %d, stepper on %d/%d/%d/%d",
           CONFIG_DECODER_ADDRESS, CONFIG_DECODER_DCC_IN_GPIO, coil[0], coil[1], coil[2], coil[3]);

  int64_t last_packet = esp_timer_get_time(), last_report = last_packet;
  bool lost = true;
  dcc_packet_t p;
  for (;;) {
    if (xQueueReceive(packets, &p, pdMS_TO_TICKS(100)) == pdTRUE) {
      last_packet = esp_timer_get_time();
      if (lost) { ESP_LOGI(TAG, "DCC signal found"); lost = false; }
      int changed = loco_decoder_packet(&loco, &p);
      if (changed) {
        apply(&loco);
        printf("cab %d: speed %d %s%s, F0 %s, F1 %s\n", loco.address, loco.speed, loco.forward ? "forward" : "reverse",
               loco.estop ? " (E-STOP)" : "", loco.fmap & 1 ? "on" : "off", (loco.fmap >> 1) & 1 ? "on" : "off");
      }
    }
    int64_t now = esp_timer_get_time();
    if (!lost && now - last_packet > (int64_t)CONFIG_DECODER_SIGNAL_LOST_MS * 1000) {
      ESP_LOGW(TAG, "no DCC for %d ms: stopping", CONFIG_DECODER_SIGNAL_LOST_MS);
      lost = true;
      target_rate = 0;
    }
    if (now - last_report > 10000000) {
      last_report = now;
      printf("packets %lu (for us %lu), bad half-bits %lu, checksum errors %lu, rate %.0f half-steps/s\n",
             (unsigned long)loco.packets, (unsigned long)loco.for_us, (unsigned long)dec.bad_halves,
             (unsigned long)dec.checksum_errors, rate);
    }
  }
}
