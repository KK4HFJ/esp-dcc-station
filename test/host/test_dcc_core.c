// Host tests for dcc_core (packets, bit stream, decoder). From test/host:
//   cc -std=c11 -Wall -Wextra -I../../components/dcc_core/include
//      ../../components/dcc_core/*.c test_dcc_core.c -o test_dcc_core && ./test_dcc_core
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "dcc_packet.h"
#include "dcc_stream.h"
#include "dcc_decode.h"

static int fails;
#define CHECK(c, msg) do { if (c) printf("ok:   %s\n", msg); else { printf("FAIL: %s\n", msg); fails++; } } while (0)

static bool bytes_are(const dcc_packet_t *p, int n, const uint8_t *want) {
  return p->len == n && memcmp(p->b, want, (size_t)n) == 0;
}

// ---- a packet source that plays a fixed list, round and round ------------------------
typedef struct { const dcc_packet_t *list; int n, i; uint8_t preamble; } list_src_t;
static bool list_next(void *ctx, dcc_packet_t *out, uint8_t *pre) {
  list_src_t *s = ctx;
  *out = s->list[s->i];
  s->i = (s->i + 1) % s->n;
  *pre = s->preamble;
  return true;
}

// ---- collect what the decoder hands back ----------------------------------------------
typedef struct { dcc_packet_t got[64]; int n; } sink_t;
static void collect(void *ctx, const dcc_packet_t *p) {
  sink_t *s = ctx;
  if (s->n < 64) s->got[s->n++] = *p;
}

// Run the stream into the decoder: each bit is a high half then a low half.
// jitter: +/- us added to each half (pseudo-random), skip: halves dropped at the start
static void pump(dcc_stream_t *st, dcc_decoder_t *d, int bits, int jitter, int skip) {
  unsigned r = 12345;
  for (int i = 0; i < bits; i++) {
    int b = dcc_stream_next_bit(st);
    int h = b ? DCC_ONE_HALF_US : DCC_ZERO_HALF_US;
    for (int k = 0; k < 2; k++) {
      r = r * 1103515245u + 12345u;
      int j = jitter ? (int)((r >> 16) % (unsigned)(2 * jitter + 1)) - jitter : 0;
      if (skip > 0) { skip--; continue; }
      dcc_decode_half(d, (uint32_t)(h + j));
    }
  }
}

int main(void) {
  dcc_packet_t p;

  // ---- packets: worked by hand from S-9.2 / S-9.2.1 ----
  dcc_speed128(&p, 3, dcc_speed_byte(40, true, false));
  CHECK(bytes_are(&p, 4, (const uint8_t[]){0x03, 0x3F, 0xA9, 0x95}), "cab 3, step 40 forward = 03 3F A9 95");
  dcc_speed128(&p, 3, dcc_speed_byte(0, false, false));
  CHECK(bytes_are(&p, 4, (const uint8_t[]){0x03, 0x3F, 0x00, 0x3C}), "cab 3 stop, reverse = 03 3F 00 3C");
  CHECK(dcc_speed_byte(126, true, false) == 0xFF && dcc_speed_byte(5, true, true) == 0x81, "speed byte: step 126 = FF, e-stop = 81");
  dcc_speed128(&p, 1225, dcc_speed_byte(1, true, false));
  CHECK(bytes_are(&p, 5, (const uint8_t[]){0xC4, 0xC9, 0x3F, 0x82, 0xC4 ^ 0xC9 ^ 0x3F ^ 0x82}), "long address 1225 = C4 C9");
  CHECK(!dcc_speed128(&p, 10240, 0), "address 10240 refused");
  dcc_functions(&p, 3, 0, 0x01);
  CHECK(bytes_are(&p, 3, (const uint8_t[]){0x03, 0x90, 0x93}), "cab 3 F0 on = 03 90 93");
  dcc_functions(&p, 3, 0, 0x1E);
  CHECK(p.b[1] == 0x8F, "F1-F4 on, F0 off = 8F");
  dcc_functions(&p, 3, 1, 1u << 5);
  CHECK(p.b[1] == 0xB1, "F5 = B1");
  dcc_functions(&p, 3, 2, 1u << 12);
  CHECK(p.b[1] == 0xA8, "F12 = A8");
  dcc_functions(&p, 3, 3, 1u << 13);
  CHECK(p.len == 4 && p.b[1] == 0xDE && p.b[2] == 0x01, "F13 = DE 01");
  dcc_functions(&p, 3, 4, 1u << 28);
  CHECK(p.len == 4 && p.b[1] == 0xDF && p.b[2] == 0x80, "F28 = DF 80");
  CHECK(dcc_function_group(0) == 0 && dcc_function_group(8) == 1 && dcc_function_group(13) == 3 && dcc_function_group(29) == -1, "function groups");
  dcc_idle(&p);
  CHECK(bytes_are(&p, 3, (const uint8_t[]){0xFF, 0x00, 0xFF}), "idle = FF 00 FF");
  dcc_reset(&p);
  CHECK(bytes_are(&p, 3, (const uint8_t[]){0x00, 0x00, 0x00}), "reset = 00 00 00");
  dcc_estop_all(&p);
  CHECK(bytes_are(&p, 4, (const uint8_t[]){0x00, 0x3F, 0x01, 0x3E}), "broadcast e-stop = 00 3F 01 3E");
  dcc_accessory(&p, 1, 0, 1, true);
  CHECK(bytes_are(&p, 3, (const uint8_t[]){0x81, 0xF9, 0x81 ^ 0xF9}), "accessory board 1 port 0 output 1 on = 81 F9");
  dcc_accessory(&p, 300, 2, 0, false);
  CHECK(p.b[0] == (0x80 | (300 & 0x3F)) && p.b[1] == (0x80 | ((~(300 >> 6) & 7) << 4) | 0x04), "accessory board 300: high address bits inverted");
  dcc_sm_write_byte(&p, 1, 3);
  CHECK(bytes_are(&p, 4, (const uint8_t[]){0x7C, 0x00, 0x03, 0x7F}), "service mode: write CV1 = 3 is 7C 00 03 7F");
  dcc_sm_verify_byte(&p, 29, 6);
  CHECK(p.b[0] == 0x74 && p.b[1] == 28 && p.b[2] == 6, "service mode: verify CV29 = 6");
  dcc_sm_write_byte(&p, 1024, 1);
  CHECK(p.b[0] == 0x7F && p.b[1] == 0xFF, "service mode: CV1024 uses the top address bits");
  dcc_sm_bit(&p, 29, 5, 1, true);
  CHECK(p.b[0] == 0x78 && p.b[2] == 0xFD, "service mode: write bit 5 of CV29 = 1 is 78 1C FD");
  CHECK(!dcc_sm_write_byte(&p, 0, 1) && !dcc_sm_write_byte(&p, 1025, 1), "CV 0 and 1025 refused");

  // ---- stream: the exact bit sequence of one packet ----
  {
    dcc_packet_t idle; dcc_idle(&idle);
    list_src_t src = {&idle, 1, 0, 16};
    dcc_stream_t st; dcc_stream_init(&st, list_next, &src);
    char got[80] = {0};
    for (int i = 0; i < 16 + 1 + 8 + 1 + 8 + 1 + 8 + 1; i++) got[i] = (char)('0' + dcc_stream_next_bit(&st));
    const char *want = "1111111111111111" "0" "11111111" "0" "00000000" "0" "11111111" "1";
    CHECK(strcmp(got, want) == 0, "idle packet bits: 16 preamble, start, FF, sep, 00, sep, FF, end");
  }

  // ---- stream -> decoder round trip, five kinds of packet ----
  dcc_packet_t list[5];
  dcc_speed128(&list[0], 3, dcc_speed_byte(40, true, false));
  dcc_functions(&list[1], 3, 0, 0x01);
  dcc_speed128(&list[2], 1225, dcc_speed_byte(63, false, false));
  dcc_accessory(&list[3], 7, 1, 1, true);
  dcc_idle(&list[4]);
  {
    list_src_t src = {list, 5, 0, 16};
    dcc_stream_t st; dcc_stream_init(&st, list_next, &src);
    sink_t sink = {0};
    dcc_decoder_t d; dcc_decode_init(&d, collect, &sink);
    pump(&st, &d, 2000, 0, 0);
    bool all = sink.n >= 20;
    for (int i = 0; i < sink.n && all; i++) all = dcc_packet_equal(&sink.got[i], &list[i % 5]);
    CHECK(all, "round trip: every packet decodes back exactly, in order");
    CHECK(d.checksum_errors == 0 && d.framing_errors == 0 && d.bad_halves == 0 && d.mispaired == 0, "round trip: no errors");
    CHECK(d.one_lo == 58 && d.one_hi == 58 && d.zero_lo == 100 && d.zero_hi == 100, "round trip: halves are 58 and 100 us");
  }

  // ---- starting mid-stream and half a bit out of step: it still locks on ----
  {
    list_src_t src = {list, 5, 0, 16};
    dcc_stream_t st; dcc_stream_init(&st, list_next, &src);
    sink_t sink = {0};
    dcc_decoder_t d; dcc_decode_init(&d, collect, &sink);
    pump(&st, &d, 2000, 0, 37);              // drop 37 halves: lands mid-byte, odd = out of step
    CHECK(sink.n >= 20 && d.checksum_errors == 0 && d.framing_errors == 0, "joins mid-stream, out of step, and locks on");
  }

  // ---- timing jitter within the NMRA receive window is fine ----
  {
    list_src_t src = {list, 5, 0, 16};
    dcc_stream_t st; dcc_stream_init(&st, list_next, &src);
    sink_t sink = {0};
    dcc_decoder_t d; dcc_decode_init(&d, collect, &sink);
    pump(&st, &d, 2000, 4, 0);
    CHECK(sink.n >= 20 && d.checksum_errors == 0 && d.bad_halves == 0, "+/-4 us jitter: still decodes");
    CHECK(d.one_lo >= 54 && d.one_hi <= 62, "jitter shows up in the half-bit stats");
  }

  // ---- a corrupted bit is caught by the checksum ----
  {
    dcc_packet_t bad = list[0];
    bad.b[2] ^= 0x04;                        // flip a data bit, keep the old XOR byte
    list_src_t src = {&bad, 1, 0, 16};
    dcc_stream_t st; dcc_stream_init(&st, list_next, &src);
    sink_t sink = {0};
    dcc_decoder_t d; dcc_decode_init(&d, collect, &sink);
    d.synced = true; dcc_decode_reset_stats(&d);
    pump(&st, &d, 500, 0, 0);
    CHECK(sink.n == 0 && d.checksum_errors > 0, "a flipped bit fails the checksum and isn't delivered");
  }

  // ---- a stretched half (a gap in the output) is reported ----
  {
    list_src_t src = {list, 5, 0, 16};
    dcc_stream_t st; dcc_stream_init(&st, list_next, &src);
    sink_t sink = {0};
    dcc_decoder_t d; dcc_decode_init(&d, collect, &sink);
    pump(&st, &d, 400, 0, 0);
    dcc_decode_half(&d, 75);                 // neither a 1 nor a 0
    pump(&st, &d, 400, 0, 0);
    CHECK(d.bad_halves == 1, "a 75 us half (neither 1 nor 0) is counted as bad");
  }

  // ---- service-mode preamble ----
  {
    dcc_packet_t w; dcc_sm_write_byte(&w, 1, 3);
    list_src_t src = {&w, 1, 0, DCC_PREAMBLE_PROG};
    dcc_stream_t st; dcc_stream_init(&st, list_next, &src);
    int ones = 0;
    while (dcc_stream_next_bit(&st) == 1) ones++;
    CHECK(ones == DCC_PREAMBLE_PROG, "programming track packets get the long preamble");
  }

  printf(fails ? "\n%d FAILED\n" : "\nall passed\n", fails);
  return fails ? 1 : 0;
}
