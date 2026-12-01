// tracks_hw.c: drives the two track outputs (phase 4), each a Pololu DRV8874 carrier in PH/EN
// mode (PMODE tied to GND), from g_station.tracks (components/dcc_station/tracks.c).
//
// Per output: PH (direction, or the DCC signal), EN (on/off, or the DC PWM), CS (the driver's
// current output, ~1.1 V/A, to an ADC1 pin) and FLT (the driver's fault output, open drain,
// low = fault). One SLEEP pin wakes both drivers once the pins are set up.
//
//   MAIN (or PROG while JOINed): PH = the RMT DCC signal (routed through the GPIO matrix, the
//        same signal as DCC_MAIN_GPIO), EN = high
//   DC / DCX: PH = direction, EN = 20 kHz PWM (LEDC), duty from the cab's speed step
//   PROG (not JOINed): PH = the RMT service-mode signal from DCC_PROG_GPIO, EN = high
//   off, NONE, tripped: EN = low
//
// Programming track: every tick the PROG output's current and the bench ACK pin go to
// prog_sample(); while an operation runs, station_poll() moves it on and sends the answer.
//
// A 1 ms task reads the current, runs the trip logic and updates the pins. No H-bridge yet?
// An LED on EN shows the PWM, an LED on PH the direction, a pot on CS fakes the current and a
// jumper from FLT to GND fakes a driver fault.
#include "tracks_hw.h"
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_rom_gpio.h"
#include "soc/gpio_reg.h"
#include "soc/gpio_sig_map.h"
#include "esp_log.h"
#include "nvs.h"
#include "sdkconfig.h"
#include "board.h"
#include "app.h"

static const char *TAG = "tracks";

typedef struct {
  int ph, en, cs, flt;
} out_pins_t;

static const out_pins_t pins[TRACKS] = {
    {TRACK_A_PH_GPIO, TRACK_A_EN_GPIO, TRACK_A_CS_GPIO, TRACK_A_FLT_GPIO},
    {TRACK_B_PH_GPIO, TRACK_B_EN_GPIO, TRACK_B_CS_GPIO, TRACK_B_FLT_GPIO},
};

#define PWM_BITS 10
#define PWM_FULL (1 << PWM_BITS)                     // LEDC: duty == 2^bits is 100 % on

typedef enum { DRIVE_OFF, DRIVE_DCC, DRIVE_DC, DRIVE_PROG } drive_t;

typedef struct {
  drive_t drive;
  int duty;                                          // LEDC duty last set
  int ph_level;                                      // DC: last PH level
  int ma_avg;                                        // smoothed, x16
  adc_channel_t chan;
  adc_cali_handle_t cali;
} out_state_t;

static out_state_t outs[TRACKS];
static adc_oneshot_unit_handle_t adc;
static uint32_t dcc_signal;                          // the GPIO-matrix signal the RMT drives
static uint32_t prog_signal;                         // ...and the PROG one

// ---- pins --------------------------------------------------------------------------------
static void set_duty(int i, int duty) {
  if (outs[i].duty == duty) return;
  outs[i].duty = duty;
  ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i, duty);
  ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i);
}

static void ph_dcc(int i, uint32_t signal) {
  esp_rom_gpio_connect_out_signal(pins[i].ph, signal, false, false);
}

static void ph_gpio(int i, int level) {
  esp_rom_gpio_connect_out_signal(pins[i].ph, SIG_GPIO_OUT_IDX, false, false);
  gpio_set_level(pins[i].ph, level);
  outs[i].ph_level = level;
}

// Change what an output does. EN goes low first, and stays low for this 1 ms tick.
static void set_drive(int i, drive_t d) {
  if (outs[i].drive == d) return;
  set_duty(i, 0);
  if (d == DRIVE_DCC) ph_dcc(i, dcc_signal);
  else if (d == DRIVE_PROG) ph_dcc(i, prog_signal);
  else ph_gpio(i, 0);
  outs[i].drive = d;
}

static int read_ma(int i) {
  int raw = 0, mv = 0;
  if (adc_oneshot_read(adc, outs[i].chan, &raw) != ESP_OK) return 0;
  if (!outs[i].cali || adc_cali_raw_to_voltage(outs[i].cali, raw, &mv) != ESP_OK) mv = raw * 3100 / 4095;
  return mv * 1000 / CONFIG_STATION_CS_MV_PER_A;
}

static adc_cali_handle_t make_cali(adc_unit_t unit, adc_channel_t chan) {
  adc_cali_handle_t h = NULL;
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
  adc_cali_curve_fitting_config_t c = {.unit_id = unit, .chan = chan, .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT};
  if (adc_cali_create_scheme_curve_fitting(&c, &h) != ESP_OK) h = NULL;
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
  (void)chan;
  adc_cali_line_fitting_config_t c = {.unit_id = unit, .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT};
  if (adc_cali_create_scheme_line_fitting(&c, &h) != ESP_OK) h = NULL;
#endif
  return h;
}

// ---- the 1 ms loop -----------------------------------------------------------------------
// The first output in PROG mode is the programming track (as station.c picks it).
static int prog_output(void) {
  for (int i = 0; i < TRACKS; i++) if (g_station.tracks.t[i].mode == TRACK_PROG) return i;
  return -1;
}

static void report(int i, track_event_t ev, int ma, bool fault) {
  char line[120];
  const track_t *t = &g_station.tracks.t[i];
  if (ev == TRACK_EV_TRIPPED && fault)
    snprintf(line, sizeof line, "<* Output %c driver fault (%d mA); off, retry in %lu s *>\n", track_letter(i), ma,
             (unsigned long)(track_backoff_ms(t->tries) / 1000));
  else if (ev == TRACK_EV_TRIPPED)
    snprintf(line, sizeof line, "<* Output %c overload: %d mA; off, retry in %lu s *>\n", track_letter(i), ma,
             (unsigned long)(track_backoff_ms(t->tries) / 1000));
  else
    snprintf(line, sizeof line, "<* Output %c: retrying *>\n", track_letter(i));
  ESP_LOGW(TAG, "%.*s", (int)strlen(line) - 1, line);
  xSemaphoreTake(g_station_mutex, portMAX_DELAY);
  g_station.io.broadcast(g_station.io.ctx, line);
  xSemaphoreGive(g_station_mutex);
}

static void tracks_task(void *arg) {
  (void)arg;
  for (;;) {
    vTaskDelay(1);                                   // FREERTOS_HZ = 1000: about every 1 ms, always yielding
    uint32_t now = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    tracks_t *ts = &g_station.tracks;
    g_station.now = now;                             // a programming command starts its clock from this
    for (int i = 0; i < TRACKS; i++) {
      track_t *t = &ts->t[i];
      int ma = read_ma(i);
      bool fault = pins[i].flt >= 0 && gpio_get_level(pins[i].flt) == 0;
      outs[i].ma_avg += ma - outs[i].ma_avg / 16;
      t->ma = outs[i].ma_avg / 16;
      track_event_t ev = tracks_sample(ts, i, ma, fault, now);
      if (ev != TRACK_EV_NONE) report(i, ev, ma, fault);
      if (t->mode == TRACK_PROG && i == prog_output())
        prog_sample(&g_station.prog, ma, gpio_get_level(PROG_ACK_GPIO) == 1, now);

      drive_t want = DRIVE_OFF;
      if (track_live(t)) {
        if (t->mode == TRACK_MAIN || (t->mode == TRACK_PROG && g_station.joined)) want = DRIVE_DCC;
        else if (t->mode == TRACK_PROG) want = DRIVE_PROG;
        else if (t->mode == TRACK_DC || t->mode == TRACK_DCX) want = DRIVE_DC;
      }
      if (want != outs[i].drive) { set_drive(i, want); continue; }   // EN low for this tick
      if (want == DRIVE_DCC || want == DRIVE_PROG) { set_duty(i, PWM_FULL); continue; }
      if (want == DRIVE_DC) {
        uint8_t sb = 0; uint32_t fm;
        bool fwd = true;
        int pm = sched_get(g_station.sched, t->cab, &sb, &fm) ? track_dc_duty(ts, i, sb, &fwd) : 0;
        if ((fwd ? 1 : 0) != outs[i].ph_level) {     // reversing: drop EN for a tick first
          set_duty(i, 0);
          ph_gpio(i, fwd ? 1 : 0);
          continue;
        }
        set_duty(i, pm * PWM_FULL / 1000);
        continue;
      }
      set_duty(i, 0);
    }
    // A programming operation: next step, or its answer. Never wait for the station here (the
    // trip timing runs in this loop); if a command holds it, try again next tick.
    if (prog_busy(&g_station.prog) && xSemaphoreTake(g_station_mutex, 0) == pdTRUE) {
      station_poll(&g_station, now);
      xSemaphoreGive(g_station_mutex);
    }
  }
}

// ---- NVS: the outputs' modes ---------------------------------------------------------------
typedef struct { uint8_t mode; uint16_t cab; } saved_mode_t;

void tracks_hw_save(void) {
  saved_mode_t m[TRACKS];
  for (int i = 0; i < TRACKS; i++) { m[i].mode = (uint8_t)g_station.tracks.t[i].mode; m[i].cab = g_station.tracks.t[i].cab; }
  nvs_handle_t h;
  if (nvs_open("tracks", NVS_READWRITE, &h) != ESP_OK) return;
  nvs_set_blob(h, "modes", m, sizeof m);
  nvs_commit(h);
  nvs_close(h);
}

void tracks_hw_load(void) {
  tracks_t *ts = &g_station.tracks;
  ts->limit_ma = CONFIG_STATION_TRACK_LIMIT_MA;
  ts->limit_prog_ma = CONFIG_STATION_PROG_LIMIT_MA;
  ts->dc_min_pm = CONFIG_STATION_DC_START_PERMILLE;
  ts->dc_max_pm = 1000;
  saved_mode_t m[TRACKS];
  size_t n = sizeof m;
  nvs_handle_t h;
  bool have = false;
  if (nvs_open("tracks", NVS_READONLY, &h) == ESP_OK) {
    have = nvs_get_blob(h, "modes", m, &n) == ESP_OK && n == sizeof m;
    nvs_close(h);
  }
  const char *defaults[TRACKS] = {CONFIG_STATION_TRACK_A_MODE, CONFIG_STATION_TRACK_B_MODE};
  for (int i = 0; i < TRACKS; i++) {
    track_mode_t mode = TRACK_NONE; uint16_t cab = 0;
    if (have && m[i].mode <= TRACK_DCX) { mode = (track_mode_t)m[i].mode; cab = m[i].cab; }
    else if (!track_parse_text(defaults[i], &mode, &cab)) ESP_LOGW(TAG, "menuconfig: output %c mode \"%s\"?", track_letter(i), defaults[i]);
    ts->t[i].mode = mode;
    ts->t[i].cab = cab;
    ts->t[i].on = false;                             // every output starts off
  }
}

// ---- start ---------------------------------------------------------------------------------
void tracks_hw_start(void) {
  // Which matrix signal drives DCC_MAIN_GPIO (the RMT TX channel): PH pins in MAIN mode get it too.
  dcc_signal = REG_GET_FIELD(GPIO_FUNC0_OUT_SEL_CFG_REG + 4 * DCC_MAIN_GPIO, GPIO_FUNC0_OUT_SEL);
  prog_signal = REG_GET_FIELD(GPIO_FUNC0_OUT_SEL_CFG_REG + 4 * DCC_PROG_GPIO, GPIO_FUNC0_OUT_SEL);
  ESP_LOGI(TAG, "matrix signals: MAIN %lu, PROG %lu", (unsigned long)dcc_signal, (unsigned long)prog_signal);

  // the bench ACK line: high = ACK; pulled down so an open input reads no ACK
  gpio_reset_pin(PROG_ACK_GPIO);
  gpio_set_direction(PROG_ACK_GPIO, GPIO_MODE_INPUT);
  gpio_pulldown_en(PROG_ACK_GPIO);

  // SLEEP low (drivers asleep) while everything else is set up
  gpio_reset_pin(TRACK_SLEEP_GPIO);
  gpio_set_direction(TRACK_SLEEP_GPIO, GPIO_MODE_OUTPUT);
  gpio_set_level(TRACK_SLEEP_GPIO, 0);

  ledc_timer_config_t tc = {.speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = PWM_BITS, .timer_num = LEDC_TIMER_0,
                            .freq_hz = CONFIG_STATION_DC_PWM_HZ, .clk_cfg = LEDC_AUTO_CLK};
  ESP_ERROR_CHECK(ledc_timer_config(&tc));

  adc_oneshot_unit_init_cfg_t ucfg = {.unit_id = ADC_UNIT_1};
  ESP_ERROR_CHECK(adc_oneshot_new_unit(&ucfg, &adc));

  for (int i = 0; i < TRACKS; i++) {
    gpio_reset_pin(pins[i].ph);
    gpio_set_direction(pins[i].ph, GPIO_MODE_OUTPUT);
    ph_gpio(i, 0);
    ledc_channel_config_t cc = {.gpio_num = pins[i].en, .speed_mode = LEDC_LOW_SPEED_MODE, .channel = (ledc_channel_t)i,
                                .timer_sel = LEDC_TIMER_0, .duty = 0, .hpoint = 0};
    ESP_ERROR_CHECK(ledc_channel_config(&cc));
    outs[i].duty = 0;
    outs[i].drive = DRIVE_OFF;

    adc_unit_t unit;
    ESP_ERROR_CHECK(adc_oneshot_io_to_channel(pins[i].cs, &unit, &outs[i].chan));
    if (unit != ADC_UNIT_1) ESP_LOGE(TAG, "output %c: CS on GPIO %d is not an ADC1 pin", track_letter(i), pins[i].cs);
    adc_oneshot_chan_cfg_t ch = {.atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT};
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc, outs[i].chan, &ch));
    outs[i].cali = make_cali(ADC_UNIT_1, outs[i].chan);

    if (pins[i].flt >= 0) {
      gpio_reset_pin(pins[i].flt);
      gpio_set_direction(pins[i].flt, GPIO_MODE_INPUT);
      gpio_pullup_en(pins[i].flt);                   // open drain; GPIO 34-39 on the classic need a 10 k pull-up
    }
  }

  gpio_set_level(TRACK_SLEEP_GPIO, 1);              // wake the drivers (PMODE is latched now: tie it to GND)
  // On the second core, away from Wi-Fi (core 0). The trip timing uses real timestamps, so a late
  // tick only makes it a little slower, never wrong.
  xTaskCreatePinnedToCore(tracks_task, "tracks", 4096, NULL, 10, NULL, portNUM_PROCESSORS - 1);
  for (int i = 0; i < TRACKS; i++) {
    char line[24];
    track_line(&g_station.tracks, i, line, sizeof line);
    ESP_LOGI(TAG, "output %c: PH %d, EN %d, CS %d, FLT %d, %.*s", track_letter(i), pins[i].ph, pins[i].en, pins[i].cs,
             pins[i].flt, (int)strlen(line) - 1, line);
  }
}

// <D TRACKS>: one line per output.
void tracks_hw_diag(int client) {
  char line[160];
  for (int i = 0; i < TRACKS; i++) {
    const track_t *t = &g_station.tracks.t[i];
    const char *d = outs[i].drive == DRIVE_DCC ? "DCC" : outs[i].drive == DRIVE_PROG ? "PROG" : outs[i].drive == DRIVE_DC ? "PWM" : "off";
    char ph[8];
    if (outs[i].drive == DRIVE_DCC || outs[i].drive == DRIVE_PROG) snprintf(ph, sizeof ph, "%s", d);
    else snprintf(ph, sizeof ph, "%d", outs[i].ph_level);
    snprintf(line, sizeof line, "<* Output %c %s%s%.0u: power %s%s, driving %s, duty %d%%, PH %s, %d mA (limit %d), fault %s *>\n",
             track_letter(i), track_mode_name(t->mode), t->cab ? " " : "", t->cab, t->on ? "on" : "off",
             t->tripped ? " (TRIPPED)" : "", d, outs[i].duty * 100 / PWM_FULL, ph, t->ma,
             track_limit(&g_station.tracks, i), t->fault ? "YES" : "no");
    g_station.io.reply(g_station.io.ctx, client, line);
  }
}
