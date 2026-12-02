// Host tests for the scheduler and station (phase 2). From test/host:
//   cc -std=c11 -Wall -Wextra -I../../components/dcc_core/include -I../../components/dcc_station/include
//      ../../components/dcc_core/*.c ../../components/dcc_station/*.c test_station.c -o test_station
#include <stdio.h>
#include <string.h>
#include "scheduler.h"
#include "station.h"
#include "dcc_stream.h"
#include "dcc_decode.h"
#include "loco_decoder.h"

static int fails;
#define CHECK(c, msg) do { if (c) printf("ok:   %s\n", msg); else { printf("FAIL: %s\n", msg); fails++; } } while (0)

static dcc_packet_t next(scheduler_t *s) { dcc_packet_t p; uint8_t pre; scheduler_next(s, &p, &pre); return p; }
static bool is_idle(const dcc_packet_t *p) { return p->len == 3 && p->b[0] == 0xFF && p->b[1] == 0; }
static bool is_speed(const dcc_packet_t *p, int cab, uint8_t sb) { return p->len == 4 && p->b[0] == cab && p->b[1] == 0x3F && p->b[2] == sb; }
static bool is_f0(const dcc_packet_t *p, int cab) { return p->len == 3 && p->b[0] == cab && (p->b[1] & 0xE0) == 0x80; }

static char outbuf[2048];
static void cap(void *ctx, int c, const char *t) { (void)ctx; (void)c; strncat(outbuf, t, sizeof outbuf - strlen(outbuf) - 1); }
static void capb(void *ctx, const char *t) { (void)ctx; strncat(outbuf, t, sizeof outbuf - strlen(outbuf) - 1); }
static int powered = -1;
static void pw(void *ctx, bool m, bool p) { (void)ctx; powered = m * 2 + p; }

typedef struct { int n, bad; } sink_t;
static void count(void *ctx, const dcc_packet_t *p) { (void)p; ((sink_t *)ctx)->n++; }

int main(void) {
  static scheduler_t s;
  scheduler_init(&s);
  dcc_packet_t p = next(&s);
  CHECK(is_idle(&p), "nothing to do: idle packets");

  sched_set_speed(&s, 3, dcc_speed_byte(40, true, false));
  dcc_packet_t a = next(&s), b = next(&s);
  CHECK(is_speed(&a, 3, 0xA9) && is_speed(&b, 3, 0xA9), "new speed goes out at once, twice");
  dcc_packet_t r1 = next(&s), r2 = next(&s), r3 = next(&s);
  CHECK(is_speed(&r1, 3, 0xA9) && is_f0(&r2, 3) && is_speed(&r3, 3, 0xA9), "then refresh: speed, F0-F4, speed...");

  sched_set_speed(&s, 1225, dcc_speed_byte(10, false, false));
  for (int i = 0; i < 2; i++) next(&s);           // the two immediate copies
  int seen3 = 0, seen1225 = 0;
  for (int i = 0; i < 20; i++) {
    dcc_packet_t q = next(&s);
    if (q.b[0] == 3) seen3++;
    if (q.b[0] == 0xC4 && q.b[1] == 0xC9) seen1225++;
  }
  CHECK(seen3 >= 8 && seen1225 >= 8, "two locos share the refresh evenly");

  sched_set_function(&s, 3, 6, true);
  dcc_packet_t f = next(&s);
  CHECK(f.b[0] == 3 && f.b[1] == 0xB2, "F6 on: group F5-F8 (B2) sent at once");
  for (int i = 0; i < 1; i++) next(&s);
  bool g1 = false;
  for (int i = 0; i < 40; i++) { dcc_packet_t q = next(&s); if (q.b[0] == 3 && (q.b[1] & 0xF0) == 0xB0) g1 = true; }
  CHECK(g1, "a function group that's been used is kept in the refresh");

  sched_estop_all(&s);
  dcc_packet_t e = next(&s);
  uint8_t sb; uint32_t fm;
  sched_get(&s, 3, &sb, &fm);
  CHECK(e.b[0] == 0 && e.b[1] == 0x3F && e.b[2] == 0x01, "e-stop: broadcast e-stop goes first");
  CHECK(sb == 0x81, "e-stop: cab 3 now e-stopped, still forward");

  sched_forget(&s, 0);
  for (int i = 0; i < 8; i++) next(&s);
  p = next(&s);
  CHECK(is_idle(&p), "forget all: back to idles");

  // ---- the station queues turnout packets and reports power ----
  static scheduler_t s2;
  static station_t st;
  scheduler_init(&s2);
  station_io_t io = {cap, capb, pw, NULL, NULL, NULL, NULL};
  station_init(&st, &s2, &io, "TEST");
  outbuf[0] = 0;
  station_command(&st, 1, "T 2 1");
  dcc_packet_t t1 = next(&s2);
  CHECK(!strcmp(outbuf, "<H 2 1>\n"), "<T 2 1> answers <H 2 1>");
  CHECK(t1.len == 3 && (t1.b[0] & 0xC0) == 0x80 && (t1.b[1] & 0x08) && (t1.b[1] & 0x01), "turnout 2 thrown: accessory packet, output 1, coil on");
  int on = 1, off = 0;
  for (int i = 0; i < 6; i++) { dcc_packet_t q = next(&s2); if (q.len == 3 && (q.b[0] & 0xC0) == 0x80) { if (q.b[1] & 0x08) on++; else off++; } }
  CHECK(on == 3 && off == 1, "coil on three times, then off once");
  station_command(&st, 1, "1 MAIN");
  CHECK(powered == 2, "<1 MAIN> switches MAIN power on (callback)");
  outbuf[0] = 0;
  station_command(&st, 1, "T 7 DCC 40 2");
  station_command(&st, 1, "JT 7");
  CHECK(strstr(outbuf, "<O>") && strstr(outbuf, "<jT 7 C \"\">"), "<T 7 DCC 40 2> defines a new turnout");

  // ---- the whole chain: station -> scheduler -> bit stream -> decoder ----
  station_command(&st, 1, "t 3 63 1");
  station_command(&st, 1, "F 3 0 1");
  station_command(&st, 1, "t 1225 20 0");
  dcc_stream_t stream;
  dcc_stream_init(&stream, scheduler_next, &s2);
  sink_t sink = {0};
  dcc_decoder_t d;
  dcc_decode_init(&d, count, &sink);
  for (int i = 0; i < 4000; i++) {
    int bit = dcc_stream_next_bit(&stream);
    dcc_decode_half(&d, bit ? 58 : 100);
    dcc_decode_half(&d, bit ? 58 : 100);
  }
  CHECK(sink.n > 50 && d.checksum_errors == 0 && d.framing_errors == 0, "station -> scheduler -> stream -> decoder: every packet valid");

  // ---- phase 3 bench setup, on paper: station -> one wire -> decoder node ----
  // The decoder node times edges in an interrupt, so give every half-bit up to +/-4 us of jitter.
  {
    static scheduler_t s3;
    static station_t st3;
    scheduler_init(&s3);
    station_io_t io3 = {cap, capb, pw, NULL, NULL, NULL, NULL};
    station_init(&st3, &s3, &io3, "TEST");
    station_command(&st3, 1, "t 3 40 1");
    station_command(&st3, 1, "F 3 0 1");
    station_command(&st3, 1, "t 1225 90 0");           // someone else's loco: must be ignored
    dcc_stream_t ws;
    dcc_stream_init(&ws, scheduler_next, &s3);
    static loco_decoder_t node;
    loco_decoder_init(&node, 3);
    dcc_decoder_t nd;
    dcc_decode_init(&nd, NULL, NULL);
    unsigned r = 7;
    int changes = 0;
    for (int i = 0; i < 3000; i++) {
      int b = dcc_stream_next_bit(&ws);
      for (int k = 0; k < 2; k++) {
        r = r * 1103515245u + 12345u;
        int j = (int)((r >> 16) % 9) - 4;
        uint32_t before = nd.packets_ok;
        dcc_decode_half(&nd, (uint32_t)((b ? DCC_ONE_HALF_US : DCC_ZERO_HALF_US) + j));
        if (nd.packets_ok != before) changes += loco_decoder_packet(&node, &nd.pkt) ? 1 : 0;
      }
    }
    CHECK(node.speed == 40 && node.forward && (node.fmap & 1), "decoder node at address 3: speed 40 forward, F0 on");
    CHECK(node.for_us > 20 && nd.checksum_errors == 0, "it hears cab 3 over and over, with no checksum errors (+/-4 us jitter)");
    station_command(&st3, 1, "!");
    for (int i = 0; i < 400; i++) {
      int b = dcc_stream_next_bit(&ws);
      for (int k = 0; k < 2; k++) {
        uint32_t before = nd.packets_ok;
        dcc_decode_half(&nd, b ? DCC_ONE_HALF_US : DCC_ZERO_HALF_US);
        if (nd.packets_ok != before) loco_decoder_packet(&node, &nd.pkt);
      }
    }
    CHECK(node.estop && node.speed == 0, "<!> on the station e-stops the decoder node");
  }

  {                                                // POM: <w cab cv value>, <b cab cv bit value>
    static scheduler_t s4;
    static station_t st4;
    scheduler_init(&s4);
    station_io_t io4 = {cap, capb, pw, NULL, NULL, NULL, NULL};
    station_init(&st4, &s4, &io4, "TEST");
    loco_decoder_t dec;
    loco_decoder_init(&dec, 3);
    station_command(&st4, 0, "t 3 20 1");
    outbuf[0] = 0;
    station_command(&st4, 0, "w 3 3 25");
    CHECK(outbuf[0] == 0, "<w 3 3 25>: no reply, as DCC-EX");
    int pom = 0, run = 0, best = 0;
    for (int i = 0; i < 12; i++) {
      dcc_packet_t p = next(&s4);
      bool is_pom = p.len == 5 && p.b[0] == 3 && (p.b[1] & 0xF0) == 0xE0;
      if (is_pom) { pom++; run++; if (run > best) best = run; } else run = 0;
      loco_decoder_packet(&dec, &p);
    }
    CHECK(pom == 4 && best == 4, "four POM copies, back to back");
    CHECK(dec.cv[3] == 25 && dec.pom_writes == 1, "the fake decoder wrote CV3 = 25, once");
    station_command(&st4, 0, "b 3 29 0 1");
    for (int i = 0; i < 12; i++) { dcc_packet_t p = next(&s4); loco_decoder_packet(&dec, &p); }
    CHECK(dec.cv[29] == 0x07, "<b 3 29 0 1>: CV29 bit 0 set");
    outbuf[0] = 0;
    station_command(&st4, 0, "w 3 3");
    station_command(&st4, 0, "w 0 3 1");
    station_command(&st4, 0, "w 3 1025 1");
    station_command(&st4, 0, "w 3 3 256");
    station_command(&st4, 0, "b 3 29 8 1");
    station_command(&st4, 0, "b 3 29 0 2");
    CHECK(!strcmp(outbuf, "<X>\n<X>\n<X>\n<X>\n<X>\n<X>\n"), "bad POM arguments -> <X>");
  }

  printf(fails ? "\n%d FAILED\n" : "\nall passed\n", fails);
  return fails ? 1 : 0;
}
