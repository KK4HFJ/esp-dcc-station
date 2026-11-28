// esp-dcc-station, phase 1: prove the DCC waveform.
//
// Sends a fixed set of packets round and round on DCC_MAIN_GPIO (cab 3 at speed step 40
// forward with F0 on, cab 1225 stopped, a turnout command and idles), and every 30 seconds
// reads its own output back on LOOPBACK_IN_GPIO (jumper the two pins), decodes it and checks
// every half-bit against NMRA S-9.1. The report goes to the USB serial console.
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "board.h"
#include "dcc_packet.h"
#include "dcc_stream.h"
#include "dcc_decode.h"
#include "dcc_rmt.h"

static const char *TAG = "station";

// ---- what we send ---------------------------------------------------------------------
#define NPKT 6
static dcc_packet_t sent[NPKT];
static volatile int next_pkt;

// Called from the RMT interrupt: no blocking, no logging.
static bool source(void *ctx, dcc_packet_t *out, uint8_t *preamble) {
  (void)ctx;
  int i = next_pkt;
  *out = sent[i];
  next_pkt = (i + 1) % NPKT;
  *preamble = DCC_PREAMBLE_MAIN;
  return true;
}

// ---- what we get back -----------------------------------------------------------------
static uint32_t seen[NPKT], unexpected;

static void on_packet(void *ctx, const dcc_packet_t *p) {
  (void)ctx;
  for (int i = 0; i < NPKT; i++)
    if (dcc_packet_equal(p, &sent[i])) { seen[i]++; return; }
  unexpected++;
}

static void self_test(dcc_decoder_t *d) {
  memset(seen, 0, sizeof seen);
  unexpected = 0;
  dcc_decode_init(d, on_packet, NULL);
  // Our own output should be exact, so check it much tighter than a decoder would accept.
  esp_err_t err = dcc_rmt_loopback(LOOPBACK_IN_GPIO, 3000, d, RX_MEM_SYMBOLS);
  if (err != ESP_OK) { ESP_LOGE(TAG, "loopback failed: %s", esp_err_to_name(err)); return; }

  bool timing = d->one_lo >= 55 && d->one_hi <= 61 && d->zero_lo >= 97 && d->zero_hi <= 103;
  bool all_kinds = true;
  for (int i = 0; i < NPKT; i++) all_kinds &= seen[i] > 0;
  bool clean = d->bad_halves == 0 && d->checksum_errors == 0 && d->framing_errors == 0 && unexpected == 0;
  bool pass = d->packets_ok > 0 && timing && all_kinds && clean;

  printf("\n--- DCC loopback self-test (GPIO %d -> GPIO %d) ---\n", DCC_MAIN_GPIO, LOOPBACK_IN_GPIO);
  printf("packets decoded   %lu (speed 3: %lu, F0-4 3: %lu, speed 1225: %lu, accessory: %lu, idle: %lu, e-stop: %lu)\n",
         (unsigned long)d->packets_ok, (unsigned long)seen[0], (unsigned long)seen[1], (unsigned long)seen[2],
         (unsigned long)seen[3], (unsigned long)seen[4], (unsigned long)seen[5]);
  printf("bits              %lu ones, %lu zeros\n", (unsigned long)d->bits_one, (unsigned long)d->bits_zero);
  if (d->one_hi) printf("'1' half-bits     %u..%u us (NMRA 52-64, want 58)\n", d->one_lo, d->one_hi);
  else printf("'1' half-bits     - (none received)\n");
  if (d->zero_hi) printf("'0' half-bits     %u..%u us (NMRA >= 90, want 100)\n", d->zero_lo, d->zero_hi);
  else printf("'0' half-bits     - (none received)\n");
  printf("bad half-bits     %lu   checksum errors %lu   framing errors %lu   mispaired %lu   unexpected %lu\n",
         (unsigned long)d->bad_halves, (unsigned long)d->checksum_errors, (unsigned long)d->framing_errors,
         (unsigned long)d->mispaired, (unsigned long)unexpected);
  printf("RESULT            %s\n\n", pass ? "PASS" : "FAIL");
}

void app_main(void) {
  dcc_speed128(&sent[0], 3, dcc_speed_byte(40, true, false));
  dcc_functions(&sent[1], 3, 0, 0x01);
  dcc_speed128(&sent[2], 1225, dcc_speed_byte(0, true, false));
  dcc_accessory(&sent[3], 1, 0, 1, false);
  dcc_idle(&sent[4]);
  dcc_speed128(&sent[5], 4, dcc_speed_byte(0, true, true));

  static dcc_stream_t stream;
  dcc_stream_init(&stream, source, NULL);
  ESP_ERROR_CHECK(dcc_rmt_start(DCC_MAIN_GPIO, &stream, TX_MEM_SYMBOLS));
  ESP_LOGI(TAG, "esp-dcc-station phase 1: DCC on GPIO %d. Jumper it to GPIO %d for the self-test.",
           DCC_MAIN_GPIO, LOOPBACK_IN_GPIO);

  static dcc_decoder_t dec;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(1000));
    self_test(&dec);
    ESP_LOGI(TAG, "%lu packets sent so far", (unsigned long)stream.packets);
    vTaskDelay(pdMS_TO_TICKS(29000));
  }
}
