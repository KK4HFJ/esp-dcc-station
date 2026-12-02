// dcc-decoder-node: a logic-level DCC loco decoder on a classic ESP32 (relay1).
//
// The station's DCC output (3.3 V logic) goes straight to DCC_IN, with the grounds joined: no
// booster, no track. Every edge is timestamped by the MCPWM capture hardware (so interrupt
// latency doesn't change the measurement); the time between edges is a half-bit, which dcc_decode turns into packets and loco_decoder into speed, direction and
// functions for our address. A ULN2003 + 28BYJ-48 stepper stands in for the motor (speed step
// -> step rate, with momentum) and LEDs show F0 and F1.
//
// Wiring (defaults, change in menuconfig):
//   station GPIO 10 (S3) -> GPIO 19 here, and GND -> GND
//   ULN2003 IN1-IN4 -> GPIO 13, 14, 27, 33; ULN2003 + -> 5V (VIN), - -> GND
//   F0 LED: GPIO 2 (the DevKit's blue LED); F1 LED: GPIO 23 (with a resistor)
//   ACK line (phase 4b): GPIO 18 here -> the station's PROG_ACK_GPIO (13 on the S3)
//
// Service mode (programming track): loco_decoder answers verify/write packets; a "yes" is a
// 6 ms high pulse on the ACK line (a real decoder pulses its motor current instead). CV1, 17,
// 18 and 29 are kept in NVS, so a new address survives a reset; they're saved once service
// mode has been quiet for 2 s (a flash write stalls the capture interrupt, and this way it
// can't land in the middle of a programming sequence). The NVS CVs win over menuconfig's
// address: `idf.py erase-flash` (or <W 3> from the station) puts it back.
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#if CONFIG_DECODER_HW_CAPTURE
#include "driver/mcpwm_cap.h"
#endif
#include "esp_timer.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "sdkconfig.h"
#include "dcc_decode.h"
#include "loco_decoder.h"

static const char *TAG = "decoder";

// ---- signal in: edge timestamps -> half-bits -> packets ---------------------------------
static dcc_decoder_t dec;
static QueueHandle_t packets;

static void IRAM_ATTR on_packet(void *ctx, const dcc_packet_t *p) {
  (void)ctx;
  BaseType_t woke = pdFALSE;
  xQueueSendFromISR(packets, p, &woke);
  if (woke) portYIELD_FROM_ISR();
}

#if CONFIG_DECODER_HW_CAPTURE
// The capture unit latches its free-running counter on every edge, in hardware; this callback
// only reads the latched value, so however late it runs (critical sections in other tasks hold
// off even level-3 interrupts for several us) the half-bit length is exact.
static uint32_t last_cap, ticks_per_us;
static bool IRAM_ATTR on_cap(mcpwm_cap_channel_handle_t ch, const mcpwm_capture_event_data_t *e, void *arg) {
  (void)ch; (void)arg;
  uint32_t d = e->cap_value - last_cap;           // unsigned: right across the counter's wrap
  last_cap = e->cap_value;
  dcc_decode_half(&dec, (d + ticks_per_us / 2) / ticks_per_us);
  return false;
}

static void signal_in_start(void) {
  mcpwm_cap_timer_handle_t timer;
  mcpwm_capture_timer_config_t tcfg = {.group_id = 0, .clk_src = MCPWM_CAPTURE_CLK_SRC_DEFAULT};
  ESP_ERROR_CHECK(mcpwm_new_capture_timer(&tcfg, &timer));
  mcpwm_cap_channel_handle_t ch;
  mcpwm_capture_channel_config_t ccfg = {
      .gpio_num = CONFIG_DECODER_DCC_IN_GPIO,
      .prescale = 1,
      .flags.pos_edge = true,
      .flags.neg_edge = true,
  };
  ESP_ERROR_CHECK(mcpwm_new_capture_channel(timer, &ccfg, &ch));
  gpio_pulldown_en(CONFIG_DECODER_DCC_IN_GPIO);  // a pulled wire reads as no signal, not noise
  mcpwm_capture_event_callbacks_t cbs = {.on_cap = on_cap};
  ESP_ERROR_CHECK(mcpwm_capture_channel_register_event_callbacks(ch, &cbs, NULL));
  uint32_t hz;
  ESP_ERROR_CHECK(mcpwm_capture_timer_get_resolution(timer, &hz));
  ticks_per_us = hz / 1000000;
  ESP_ERROR_CHECK(mcpwm_capture_channel_enable(ch));
  ESP_ERROR_CHECK(mcpwm_capture_timer_enable(timer));
  ESP_ERROR_CHECK(mcpwm_capture_timer_start(timer));
  ESP_LOGI(TAG, "edges timed by MCPWM capture at %lu MHz", (unsigned long)ticks_per_us);
}
#else
static volatile int64_t last_edge;

// Fallback: timestamp each edge in a GPIO interrupt. Interrupt latency shows up as jitter
// (on the classic, ~0.4 % of half-bits land outside 52-64 us; the checksum still catches them).
static void IRAM_ATTR on_edge(void *arg) {
  (void)arg;
  int64_t now = esp_timer_get_time();
  uint32_t us = (uint32_t)(now - last_edge);
  last_edge = now;
  dcc_decode_half(&dec, us);
}

static void signal_in_start(void) {
  gpio_config_t in = {.pin_bit_mask = 1ULL << CONFIG_DECODER_DCC_IN_GPIO, .mode = GPIO_MODE_INPUT,
                      .pull_down_en = GPIO_PULLDOWN_ENABLE, .intr_type = GPIO_INTR_ANYEDGE};
  ESP_ERROR_CHECK(gpio_config(&in));
  ESP_ERROR_CHECK(gpio_install_isr_service(ESP_INTR_FLAG_IRAM | ESP_INTR_FLAG_LEVEL3));
  last_edge = esp_timer_get_time();
  ESP_ERROR_CHECK(gpio_isr_handler_add(CONFIG_DECODER_DCC_IN_GPIO, on_edge, NULL));
  ESP_LOGI(TAG, "edges timed in a GPIO interrupt");
}
#endif

// ---- the "motor": a 28BYJ-48 through a ULN2003, half-stepping -----------------------------
static const int coil[4] = {CONFIG_DECODER_STEPPER_IN1, CONFIG_DECODER_STEPPER_IN2,
                            CONFIG_DECODER_STEPPER_IN3, CONFIG_DECODER_STEPPER_IN4};
static const uint8_t half_step[8] = {0x1, 0x3, 0x2, 0x6, 0x4, 0xC, 0x8, 0x9};   // IN1..IN4 bits
static volatile float target_rate;      // half-steps per second, + forward, - reverse
static float rate, acc;
static int phase;
static bool coils_on;

#define TICK_US 1000                     // the motor runs on a 1 kHz timer
#define ACCEL 1500.0f                    // half-steps/s per second: the stepper's own inertia, so it
                                         // doesn't stall (~0.5 s to full). Momentum is CV3/CV4.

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

// ---- service mode: the ACK pulse and the CVs in NVS ---------------------------------------
static esp_timer_handle_t ack_timer;

static void ack_end(void *arg) { (void)arg; gpio_set_level(CONFIG_DECODER_ACK_GPIO, 0); }

static void ack_pulse(void) {
  if (CONFIG_DECODER_ACK_GPIO < 0) return;
  esp_timer_stop(ack_timer);                       // harmless if it isn't running
  gpio_set_level(CONFIG_DECODER_ACK_GPIO, 1);
  esp_timer_start_once(ack_timer, CONFIG_DECODER_ACK_MS * 1000);
}

// All of CV1-256 as one blob ("cvs2"). The 1 Dec build saved only CV1/17/18/29 ("cvs"): read once.
static void cvs_load(loco_decoder_t *d) {
  static uint8_t cv[LD_NCV - 1];
  size_t n = sizeof cv;
  nvs_handle_t h;
  if (nvs_open("decoder", NVS_READONLY, &h) != ESP_OK) return;
  if (nvs_get_blob(h, "cvs2", cv, &n) == ESP_OK && n == sizeof cv) {
    memcpy(&d->cv[1], cv, sizeof cv);
    loco_decoder_apply(d);
  } else {
    uint8_t old[4];
    n = sizeof old;
    if (nvs_get_blob(h, "cvs", old, &n) == ESP_OK && n == sizeof old) {
      loco_decoder_set_cv(d, 17, old[1]);
      loco_decoder_set_cv(d, 18, old[2]);
      loco_decoder_set_cv(d, 1, old[0]);
      loco_decoder_set_cv(d, 29, old[3]);
    }
  }
  nvs_close(h);
  ESP_LOGI(TAG, "CVs from NVS: address %u, CV2 %u CV3 %u CV4 %u CV5 %u CV6 %u CV19 %u CV29 %u", d->address, d->cv[2],
           d->cv[3], d->cv[4], d->cv[5], d->cv[6], d->cv[19], d->cv[29]);
}

static void cvs_save(const loco_decoder_t *d) {
  nvs_handle_t h;
  if (nvs_open("decoder", NVS_READWRITE, &h) != ESP_OK) return;
  nvs_set_blob(h, "cvs2", &d->cv[1], LD_NCV - 1);
  nvs_commit(h);
  nvs_close(h);
  ESP_LOGI(TAG, "CVs saved (address %u)", d->address);
}

// The decoder's motor output (per-mille, signed; momentum and speed curve from its CVs) sets
// the stepper's rate.
// Accessory packets (phase 5): a fake accessory decoder too. Every change is logged (the
// station sends 'on' x3 then 'off', so a throw logs two lines); the LED on DECODER_ACC_GPIO
// shows one turnout, at linear address DECODER_ACC_ADDRESS: on = thrown (output 1).
static void accessory_packet(const dcc_packet_t *p) {
  static uint16_t lb = 0xFFFF; static uint8_t lp, lo; static bool lon;
  uint16_t board; uint8_t port, out; bool on;
  if (!dcc_accessory_parse(p, &board, &port, &out, &on)) return;
  if (board == lb && port == lp && out == lo && on == lon) return;       // a repeat
  lb = board; lp = port; lo = out; lon = on;
  int linear = board ? (board - 1) * 4 + port + 1 : 0;
  printf("accessory %u/%u (linear %d): output %u %s\n", board, port, linear, out, on ? "on" : "off");
  if (on && linear == CONFIG_DECODER_ACC_ADDRESS) led(CONFIG_DECODER_ACC_GPIO, out == 1);
}

static void motor_follow(loco_decoder_t *d, uint32_t ms) {
  int out = loco_decoder_tick(d, ms);
  target_rate = (float)out * CONFIG_DECODER_MAX_RATE / 1000.0f;
  if (d->estop) rate = 0;                                  // an emergency stop has no momentum
}

static void lights(const loco_decoder_t *d) {
  led(CONFIG_DECODER_F0_GPIO, d->fmap & 1);
  led(CONFIG_DECODER_F1_GPIO, (d->fmap >> 1) & 1);
}

void app_main(void) {
  esp_err_t r = nvs_flash_init();
  if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND) { nvs_flash_erase(); nvs_flash_init(); }

  // the ACK line, low = no ACK
  if (CONFIG_DECODER_ACK_GPIO >= 0) {
    gpio_reset_pin(CONFIG_DECODER_ACK_GPIO);
    gpio_set_direction(CONFIG_DECODER_ACK_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(CONFIG_DECODER_ACK_GPIO, 0);
  }
  const esp_timer_create_args_t aargs = {.callback = ack_end, .name = "ack"};
  ESP_ERROR_CHECK(esp_timer_create(&aargs, &ack_timer));

  // outputs
  for (int i = 0; i < 4; i++) { gpio_reset_pin(coil[i]); gpio_set_direction(coil[i], GPIO_MODE_OUTPUT); }
  coils(0);
  int leds[3] = {CONFIG_DECODER_F0_GPIO, CONFIG_DECODER_F1_GPIO, CONFIG_DECODER_ACC_GPIO};
  for (int i = 0; i < 3; i++)
    if (leds[i] >= 0) { gpio_reset_pin(leds[i]); gpio_set_direction(leds[i], GPIO_MODE_OUTPUT); gpio_set_level(leds[i], 0); }

  // motor timer
  const esp_timer_create_args_t targs = {.callback = motor_tick, .name = "motor"};
  esp_timer_handle_t timer;
  ESP_ERROR_CHECK(esp_timer_create(&targs, &timer));
  ESP_ERROR_CHECK(esp_timer_start_periodic(timer, TICK_US));

  // signal in
  packets = xQueueCreate(32, sizeof(dcc_packet_t));
  dcc_decode_init(&dec, on_packet, NULL);
  signal_in_start();

  static loco_decoder_t loco;
  loco_decoder_init(&loco, CONFIG_DECODER_ADDRESS);
  cvs_load(&loco);
  ESP_LOGI(TAG, "DCC decoder, address %u: DCC in on GPIO %d, stepper on %d/%d/%d/%d, ACK on GPIO %d",
           loco.address, CONFIG_DECODER_DCC_IN_GPIO, coil[0], coil[1], coil[2], coil[3], CONFIG_DECODER_ACK_GPIO);

  int64_t last_packet = esp_timer_get_time(), last_report = last_packet, last_service = 0;
  bool lost = true, cvs_dirty = false;
  uint32_t prev_sm = 0, prev_pom = 0;
  int64_t last_tick = esp_timer_get_time();
  dcc_packet_t p;
  for (;;) {
    if (xQueueReceive(packets, &p, pdMS_TO_TICKS(10)) == pdTRUE) {
      last_packet = esp_timer_get_time();
      if (lost) { ESP_LOGI(TAG, "DCC signal found"); lost = false; }
      uint16_t was = loco.address;
      int changed = loco_decoder_packet(&loco, &p);
      if (changed & LD_ACK) ack_pulse();                     // first: the station is timing it
      if (loco.sm_packets != prev_sm) { prev_sm = loco.sm_packets; last_service = esp_timer_get_time(); }
      if (changed & LD_ACK) {
        uint16_t cv = (uint16_t)((((p.b[0] & 3) << 8) | p.b[1]) + 1);
        const char *what = (p.b[0] & 0x0C) == 0x0C ? "write" : (p.b[0] & 0x0C) == 0x04 ? "verify" : "bit";
        printf("service: %s CV%u (%02X): ACK%s\n", what, cv, p.b[2], loco.address != was ? ", new address" : "");
      }
      if (loco.pom_writes != prev_pom) {                     // ops mode (POM) on the main
        prev_pom = loco.pom_writes;
        last_service = esp_timer_get_time();
        const uint8_t *ins = &p.b[p.len - 4];                // 1110CCVV VVVVVVVV DDDDDDDD, then XOR
        unsigned cv = (unsigned)((((ins[0] & 3) << 8) | ins[1]) + 1);
        printf("POM: CV%u now %d\n", cv, loco_decoder_cv(&loco, (uint16_t)cv));
      }
      if (loco.address != was) printf("address is now %u\n", loco.address);
      accessory_packet(&p);
      if (changed & LD_CVS) cvs_dirty = true;
      if (changed & LD_FUNCTIONS) lights(&loco);
      if (changed & (LD_SPEED | LD_FUNCTIONS)) {
        printf("cab %d: speed %d %s%s, F0 %s, F1 %s\n", loco.address, loco.speed, loco.forward ? "forward" : "reverse",
               loco.estop ? " (E-STOP)" : "", loco.fmap & 1 ? "on" : "off", (loco.fmap >> 1) & 1 ? "on" : "off");
      }
    }
    int64_t now = esp_timer_get_time();
    if (now - last_tick >= 10000) {                          // momentum, every ~10 ms
      motor_follow(&loco, (uint32_t)((now - last_tick) / 1000));
      last_tick = now;
    }
    if (cvs_dirty && now - last_service > 2000000) { cvs_save(&loco); cvs_dirty = false; }
    if (!lost && now - last_packet > (int64_t)CONFIG_DECODER_SIGNAL_LOST_MS * 1000) {
      ESP_LOGW(TAG, "no DCC for %d ms: stopping", CONFIG_DECODER_SIGNAL_LOST_MS);
      lost = true;
      loco.speed = 0;                                        // stop at once
      loco.cur = 0;
    }
    if (now - last_report > 10000000) {
      static uint32_t prev_bad;
      last_report = now;
      printf("packets %lu (for us %lu, service %lu, ACKs %lu, POM %lu), bad half-bits %lu (+%lu in 10 s), checksum errors %lu, "
             "output %d/1000, rate %.0f half-steps/s\n",
             (unsigned long)loco.packets, (unsigned long)loco.for_us, (unsigned long)loco.sm_packets,
             (unsigned long)loco.sm_acks, (unsigned long)loco.pom_writes, (unsigned long)dec.bad_halves,
             (unsigned long)(dec.bad_halves - prev_bad), (unsigned long)dec.checksum_errors, loco.out, rate);
      prev_bad = dec.bad_halves;
    }
  }
}
