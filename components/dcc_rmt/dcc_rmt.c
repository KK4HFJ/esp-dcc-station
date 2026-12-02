// dcc_rmt.c: see dcc_rmt.h. Needs ESP-IDF 5.3 or later (simple encoder).
//
// Output: each DCC bit is one RMT symbol at 1 MHz, high for the first half and low for the
// second (58+58 us for a 1, 100+100 us for a 0). An H-bridge driven from this pin (and its
// inverse) turns it into the +/- track signal.
#include "dcc_rmt.h"
#include <string.h>
#include "driver/rmt_tx.h"
#include "driver/rmt_rx.h"
#include "soc/soc_caps.h"
#include "esp_log.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "dcc_rmt";

// MAIN and PROG: one never-ending transmission each
#define DCC_RMT_MAX_TX 2
static rmt_channel_handle_t tx_chan[DCC_RMT_MAX_TX];
static rmt_encoder_handle_t tx_enc[DCC_RMT_MAX_TX];
static int tx_count;

// Per channel: the stream, and how the encoder interrupt is doing (CPU cycles). A normal gap
// between calls is half the RMT buffer (~5-10 ms); a much longer one means the interrupt
// itself was held off, and the track signal would have repeated stale symbols.
typedef struct {
  dcc_stream_t *stream;
  uint32_t last, calls;
  uint32_t max_cyc, max_gap;          // since boot
  uint32_t win_cyc, win_gap;          // since the last dcc_rmt_isr_stats(.., reset_window)
} tx_ctx_t;
static tx_ctx_t tx_ctx[DCC_RMT_MAX_TX];
// The transmission's "data" (the encoder ignores it). Must be in RAM, not const: with
// CONFIG_RMT_ISR_IRAM_SAFE, rmt_transmit() refuses a payload in flash.
static uint8_t dummy = 0;

// Called by the RMT driver (in its interrupt) whenever there's room for more symbols.
// It never says "done", so the transmission never ends.
static size_t IRAM_ATTR encode_cb(const void *data, size_t data_size, size_t symbols_written,
                        size_t symbols_free, rmt_symbol_word_t *symbols, bool *done, void *arg) {
  (void)data; (void)data_size; (void)symbols_written;
  tx_ctx_t *c = arg;
  dcc_stream_t *s = c->stream;
  uint32_t t0 = (uint32_t)esp_cpu_get_cycle_count();
  if (c->calls++) {
    uint32_t gap = t0 - c->last;
    if (gap > c->max_gap) c->max_gap = gap;
    if (gap > c->win_gap) c->win_gap = gap;
  }
  c->last = t0;
  for (size_t i = 0; i < symbols_free; i++) {
    uint16_t half = dcc_stream_next_bit(s) ? DCC_ONE_HALF_US : DCC_ZERO_HALF_US;
    symbols[i].level0 = 1;
    symbols[i].duration0 = half;
    symbols[i].level1 = 0;
    symbols[i].duration1 = half;
  }
  *done = false;
  uint32_t cyc = (uint32_t)esp_cpu_get_cycle_count() - t0;
  if (cyc > c->max_cyc) c->max_cyc = cyc;
  if (cyc > c->win_cyc) c->win_cyc = cyc;
  return symbols_free;
}

esp_err_t dcc_rmt_start(int gpio, dcc_stream_t *stream, int mem_symbols) {
  if (tx_count >= DCC_RMT_MAX_TX) return ESP_ERR_NO_MEM;
  int k = tx_count;
  tx_ctx[k].stream = stream;
  rmt_tx_channel_config_t cfg = {
      .gpio_num = gpio,
      .clk_src = RMT_CLK_SRC_DEFAULT,
      .resolution_hz = 1000000,             // 1 tick = 1 us
      .mem_block_symbols = mem_symbols,
      .trans_queue_depth = 1,
  };
  esp_err_t err = rmt_new_tx_channel(&cfg, &tx_chan[k]);
  if (err != ESP_OK) return err;
  rmt_simple_encoder_config_t ecfg = {
      .callback = encode_cb,
      .arg = &tx_ctx[k],
      .min_chunk_size = 1,
  };
  err = rmt_new_simple_encoder(&ecfg, &tx_enc[k]);
  if (err != ESP_OK) return err;
  err = rmt_enable(tx_chan[k]);
  if (err != ESP_OK) return err;
  rmt_transmit_config_t tcfg = {.loop_count = 0};
  err = rmt_transmit(tx_chan[k], tx_enc[k], &dummy, sizeof dummy, &tcfg);
  if (err == ESP_OK) { tx_count++; ESP_LOGI(TAG, "DCC out on GPIO %d (TX %d, %d symbols)", gpio, k, mem_symbols); }
  return err;
}

bool dcc_rmt_isr_stats(int k, dcc_rmt_isr_stats_t *out, bool reset_window) {
  if (k < 0 || k >= tx_count) return false;
  tx_ctx_t *c = &tx_ctx[k];
  uint32_t per_us = esp_rom_get_cpu_ticks_per_us();
  out->calls = c->calls;
  out->max_us = c->max_cyc / per_us;
  out->max_gap_us = c->max_gap / per_us;
  out->win_us = c->win_cyc / per_us;
  out->win_gap_us = c->win_gap / per_us;
  if (reset_window) c->win_cyc = c->win_gap = 0;   // a racing interrupt only loses one sample
  return true;
}

// ---- loopback -------------------------------------------------------------------------

typedef struct {
  dcc_decoder_t *dec;
  volatile uint32_t chunks, symbols;
  volatile bool last;
} rx_ctx_t;

// In the RMT interrupt: decode straight away (the decoder is a few lines of arithmetic per
// half-bit), so the buffer can be reused for the next chunk.
static bool IRAM_ATTR rx_done_cb(rmt_channel_handle_t chan, const rmt_rx_done_event_data_t *ev, void *arg) {
  (void)chan;
  rx_ctx_t *c = arg;
  for (size_t i = 0; i < ev->num_symbols; i++) {
    const rmt_symbol_word_t *s = &ev->received_symbols[i];
    if (s->duration0) dcc_decode_half(c->dec, s->duration0);
    if (s->duration1) dcc_decode_half(c->dec, s->duration1);
  }
  c->chunks++;
  c->symbols += ev->num_symbols;
  if (ev->flags.is_last) c->last = true;
  return false;
}

esp_err_t dcc_rmt_loopback(int rx_gpio, uint32_t ms, dcc_decoder_t *dec, int mem_symbols) {
  rmt_channel_handle_t rx = NULL;
  rmt_rx_channel_config_t cfg = {
      .gpio_num = rx_gpio,
      .clk_src = RMT_CLK_SRC_DEFAULT,
      .resolution_hz = 1000000,
      .mem_block_symbols = mem_symbols,
  };
  esp_err_t err = rmt_new_rx_channel(&cfg, &rx);
  if (err != ESP_OK) return err;
  static rx_ctx_t ctx;
  memset(&ctx, 0, sizeof ctx);
  ctx.dec = dec;
  rmt_rx_event_callbacks_t cbs = {.on_recv_done = rx_done_cb};
  rmt_rx_register_event_callbacks(rx, &cbs, &ctx);
  rmt_enable(rx);

  static rmt_symbol_word_t buf[512];
#if SOC_RMT_SUPPORT_RX_PINGPONG
  // ESP32-S3 and newer: one long receive, handed over in chunks as the buffer fills.
  rmt_receive_config_t rcfg = {
      .signal_range_min_ns = 1000,          // ignore glitches under 1 us
      .signal_range_max_ns = 5000000,       // a level held 5 ms = the signal stopped
      .flags.en_partial_rx = true,          // DCC never pauses
  };
  err = rmt_receive(rx, buf, sizeof buf, &rcfg);
  if (err == ESP_OK) vTaskDelay(pdMS_TO_TICKS(ms));
#else
  // Classic ESP32: no ping-pong receive, so take one RMT-memory-full snapshot at a time
  // (about 10 packets each) and tell the decoder to re-sync between them.
  rmt_receive_config_t rcfg = {
      .signal_range_min_ns = 1000,
      .signal_range_max_ns = 5000000,
  };
  TickType_t end = xTaskGetTickCount() + pdMS_TO_TICKS(ms);
  while (err == ESP_OK && xTaskGetTickCount() < end) {
    ctx.last = false;
    dcc_decode_restart(dec);
    err = rmt_receive(rx, buf, sizeof buf, &rcfg);
    for (int i = 0; err == ESP_OK && !ctx.last && i < 50; i++) vTaskDelay(pdMS_TO_TICKS(10));
  }
#endif
  if (err == ESP_OK && ctx.symbols == 0)
    ESP_LOGW(TAG, "loopback: nothing received on GPIO %d - is the jumper on?", rx_gpio);
  rmt_disable(rx);
  rmt_del_channel(rx);
  ESP_LOGI(TAG, "loopback: %lu chunks, %lu symbols", (unsigned long)ctx.chunks, (unsigned long)ctx.symbols);
  return err;
}
