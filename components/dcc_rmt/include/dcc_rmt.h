// dcc_rmt.h: the DCC signal out of the ESP32's RMT peripheral, and a loopback check that
// reads it back in on another pin and decodes it.
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "dcc_stream.h"
#include "dcc_decode.h"

// Start sending: one never-ending RMT transmission. The RMT driver asks for more symbols as
// its buffer drains, and gets them straight from the stream, so there are no gaps between
// packets. The stream's packet source is called from an interrupt.
esp_err_t dcc_rmt_start(int gpio, dcc_stream_t *stream, int mem_symbols);

// How transmitter k (0 = the first started, MAIN; 1 = PROG) is being served: encoder calls,
// the longest call and the longest gap between calls (us), since boot and in the current
// window. Cycle counts are per core; the interrupt stays on the core that started it.
typedef struct {
  uint32_t calls, max_us, max_gap_us, win_us, win_gap_us;
} dcc_rmt_isr_stats_t;
bool dcc_rmt_isr_stats(int k, dcc_rmt_isr_stats_t *out, bool reset_window);

// Read the signal on rx_gpio (jumpered to the output pin) for ms milliseconds and feed
// every half-bit into the decoder. Blocks until done.
esp_err_t dcc_rmt_loopback(int rx_gpio, uint32_t ms, dcc_decoder_t *dec, int mem_symbols);
