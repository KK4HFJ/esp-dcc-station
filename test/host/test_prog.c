// Host tests for the programming track (phase 4b): prog.c on its own, then the whole loop
//   station -> prog packets -> bit stream (timed from the real bit lengths) -> dcc_decode ->
//   loco_decoder (service mode) -> ACK pin or ACK current -> prog_sample -> station_poll -> reply.
// From test/host:
//   cc -std=c11 -Wall -Wextra -I../../components/dcc_core/include -I../../components/dcc_station/include
//      ../../components/dcc_core/*.c ../../components/dcc_station/*.c test_prog.c -o test_prog && ./test_prog
#include <stdio.h>
#include <string.h>
#include "station.h"
#include "prog.h"
#include "dcc_stream.h"
#include "dcc_decode.h"
#include "loco_decoder.h"

static int fails;
#define CHECK(c, msg) do { if (c) printf("ok:   %s\n", msg); else { printf("FAIL: %s\n", msg); fails++; } } while (0)

// ---- the simulated bench -------------------------------------------------------------------
static station_t st;
static scheduler_t sched;
static dcc_stream_t pstream;
static dcc_decoder_t dec;
static loco_decoder_t node;
static bool node_attached = true;       // the decoder node is wired to output B
static bool use_current;                // ACK by current (a "real" decoder) instead of the pin
static int lag_bits;                    // bits generated but not yet on the wire (the RMT buffer)
static int ack_delay_us = 500;          // the node's time from packet to ACK
static int ack_len_us = 6000;
static uint64_t t_us;                   // simulated time
static uint64_t ack_from, ack_until;
static char out[4096];

static void cap(void *ctx, int c, const char *t) { (void)ctx; (void)c; strncat(out, t, sizeof out - strlen(out) - 1); }
static void capb(void *ctx, const char *t) { (void)ctx; strncat(out, t, sizeof out - strlen(out) - 1); }

static void on_packet(void *ctx, const dcc_packet_t *p) {
  (void)ctx;
  if (!node_attached) return;
  if (loco_decoder_packet(&node, p) & LD_ACK) { ack_from = t_us + ack_delay_us; ack_until = ack_from + ack_len_us; }
}

static uint8_t ring[512];
static int rhead, rcount;

static void tick_ms(void) {
  uint32_t ms = (uint32_t)(t_us / 1000);
  bool pulse = t_us >= ack_from && t_us < ack_until;
  int ma = 0;
  if (use_current) ma = 25 + (int)(t_us / 1000 % 7) + (pulse ? 75 : 0);    // 25-31 mA idle current, +75 mA ACK
  prog_sample(&st.prog, ma, !use_current && pulse, ms);
  station_poll(&st, ms);
}

// Run until a line starting with `expect` appears in out (or max_ms passes). Returns ms taken.
static int run_until(const char *expect, int max_ms) {
  uint64_t start = t_us, next_tick = (t_us / 1000 + 1) * 1000;
  while (t_us - start < (uint64_t)max_ms * 1000) {
    if (expect && strstr(out, expect)) break;
    int bit = dcc_stream_next_bit(&pstream);
    ring[(rhead + rcount) % 512] = (uint8_t)bit;
    rcount++;
    if (rcount <= lag_bits) continue;                   // still filling the "RMT buffer"
    int wire = ring[rhead];
    rhead = (rhead + 1) % 512;
    rcount--;
    uint32_t half = wire ? DCC_ONE_HALF_US : DCC_ZERO_HALF_US;
    bool live = st.prog_track >= 0 ? track_live(&st.tracks.t[st.prog_track]) : track_live(&st.tracks.t[1]);
    for (int h = 0; h < 2; h++) {
      if (live) dcc_decode_half(&dec, half);
      t_us += half;
      while (t_us >= next_tick) { tick_ms(); next_tick += 1000; }
    }
  }
  return (int)((t_us - start) / 1000);
}

static int cmd(const char *c, const char *expect) {
  out[0] = 0;
  station_command(&st, 0, c);
  return run_until(expect, 8000);
}

static void setup(void) {
  scheduler_init(&sched);
  station_io_t io = {cap, capb, NULL, NULL, NULL, NULL, NULL};
  station_init(&st, &sched, &io, "HOST");
  dcc_stream_init(&pstream, prog_next, &st.prog);
  dcc_decode_init(&dec, on_packet, NULL);
  loco_decoder_init(&node, 3);
  t_us = 0;
  ack_from = ack_until = 0;
  rhead = rcount = 0;
  run_until(NULL, 50);
}

// ---- prog.c on its own ---------------------------------------------------------------------
static bool is_reset(const dcc_packet_t *p) { return p->len == 3 && p->b[0] == 0 && p->b[1] == 0; }

static void unit_tests(void) {
  static prog_t p;
  dcc_packet_t k, want;
  uint8_t pre;
  prog_init(&p, 60);
  prog_next(&p, &k, &pre);
  CHECK(k.len == 3 && k.b[0] == 0xFF && pre == 22, "prog idle: idle packets, 22-bit preamble");

  CHECK(prog_start(&p, PROG_VERIFY_CV, 1, 0, 3, false, 0), "start verify CV1 == 3");
  CHECK(!prog_start(&p, PROG_READ_CV, 1, 0, 0, false, 0), "a second operation is refused while one runs");
  dcc_sm_verify_byte(&want, 1, 3);
  int r = 0, v = 0, r2 = 0, n = 0;
  while (!p.seg_done && n < 50) {
    prog_next(&p, &k, &pre); n++;
    if (is_reset(&k)) { if (v) r2++; else r++; }
    else if (dcc_packet_equal(&k, &want)) v++;
  }
  CHECK(r == 3 && v == 5 && r2 == 1 && n == 9, "verify step: reset x3, verify x5, reset x1");
  prog_next(&p, &k, &pre);
  CHECK(is_reset(&k), "between steps: resets");
  CHECK(p.window, "the ACK window is open");
  prog_sample(&p, 0, true, 0); prog_sample(&p, 0, true, 1);
  prog_sample(&p, 0, false, 2);
  CHECK(!p.acked, "a 2 ms pulse isn't an ACK");
  prog_sample(&p, 0, true, 3); prog_sample(&p, 0, true, 4); prog_sample(&p, 0, true, 5);
  CHECK(p.acked, "3 ms is");
  CHECK(prog_poll(&p, 10) == PROG_BUSY, "busy until the grace time has passed");
  CHECK(prog_poll(&p, 10 + PROG_GRACE_MS) == PROG_DONE && p.result == 3 && p.done_op == PROG_VERIFY_CV, "verify with an ACK -> 3");
  CHECK(prog_poll(&p, 40) == PROG_IDLE, "then idle");

  prog_start(&p, PROG_WRITE_CV, 1, 0, 9, true, 100);
  dcc_sm_write_byte(&want, 1, 9);
  r = v = n = 0;
  while (!p.seg_done && n < 50) { prog_next(&p, &k, &pre); n++; if (is_reset(&k)) r++; }
  CHECK(r == 20 && n == 20, "fresh power: 20 resets first");
  prog_poll(&p, 101); prog_poll(&p, 101 + PROG_GRACE_MS);
  r = v = r2 = n = 0;
  while (!p.seg_done && n < 50) {
    prog_next(&p, &k, &pre); n++;
    if (is_reset(&k)) { if (v) r2++; else r++; } else if (dcc_packet_equal(&k, &want)) v++;
  }
  CHECK(r == 3 && v == 5 && r2 == 6, "write step: reset x3, write x5, reset x6");
  prog_abort(&p);
  CHECK(prog_poll(&p, 200) == PROG_DONE && p.result == -1, "abort -> -1");

  prog_start(&p, PROG_READ_CV, 8, 0, 0, false, 1000);
  CHECK(prog_poll(&p, 1000 + PROG_STEP_TIMEOUT_MS + 1) == PROG_DONE && p.result == -1, "no packets going out -> times out, -1");

  // current ACK: baseline 30 mA, 2 ms at +80 isn't one, 4 ms is
  prog_init(&p, 60);
  for (int i = 0; i < 200; i++) prog_sample(&p, 30, false, (uint32_t)i);
  CHECK(prog_baseline(&p) >= 28 && prog_baseline(&p) <= 30, "baseline follows the idle current");
  prog_start(&p, PROG_VERIFY_CV, 1, 0, 3, false, 200);
  for (int i = 0; i < 4; i++) prog_next(&p, &k, &pre);
  prog_sample(&p, 110, false, 201); prog_sample(&p, 110, false, 202); prog_sample(&p, 30, false, 203);
  CHECK(!p.acked, "current: 2 ms at +80 mA isn't an ACK");
  for (int i = 0; i < 4; i++) prog_sample(&p, 110, false, (uint32_t)(204 + i));
  CHECK(p.acked && p.peak == 80, "4 ms at +80 mA is (peak +80)");
  prog_sample(&p, 30, false, 210);
  CHECK(prog_baseline(&p) <= 30, "the baseline doesn't move inside the window");
  prog_abort(&p); prog_poll(&p, 300);
  CHECK(!prog_start(&p, PROG_READ_CV, 0, 0, 0, false, 0) && !prog_start(&p, PROG_WRITE_ADDR, 10240, 0, 0, false, 0) &&
        !prog_start(&p, PROG_VERIFY_BIT, 1, 8, 0, false, 0), "out-of-range arguments refused");
}

// ---- the whole loop --------------------------------------------------------------------------
static void loop_tests(const char *label) {
  char m[160];
  #define LCHECK(c, what) do { snprintf(m, sizeof m, "%s: %s", label, what); CHECK(c, m); } while (0)
  setup();
  int ms = cmd("R 1", "<v 1 ");
  LCHECK(strstr(out, "<v 1 3>\n") != NULL, "<R 1> -> <v 1 3>");
  printf("      (%s took %d ms)\n", "<R 1>", ms);
  LCHECK(!st.tracks.t[1].on, "output B powered for the read and off again");
  cmd("W 1 5", "<r 1 ");
  LCHECK(strstr(out, "<r 1 5>\n") && node.address == 5, "<W 1 5> -> <r 1 5>, the decoder is now 5");
  ms = cmd("R", "<r ");
  LCHECK(strstr(out, "<r 5>\n") != NULL, "<R> -> <r 5>");
  printf("      (<R> short took %d ms)\n", ms);
  cmd("W 1225", "<w ");
  LCHECK(strstr(out, "<w 1225>\n") && node.address == 1225 && node.cv[17] == 0xC4 && node.cv[18] == 0xC9, "<W 1225> -> <w 1225>, CV17/18 set");
  ms = cmd("R", "<r ");
  LCHECK(strstr(out, "<r 1225>\n") != NULL, "<R> -> <r 1225>");
  printf("      (<R> long took %d ms)\n", ms);
  cmd("W 3", "<w ");
  LCHECK(strstr(out, "<w 3>\n") && node.address == 3 && !(node.cv[29] & 0x20), "<W 3> -> <w 3>, CV29 bit 5 clear");
  cmd("R 8 1 2", "<r 1|2|");
  LCHECK(strstr(out, "<r 1|2|8 13>\n") != NULL, "<R 8 1 2> -> <r 1|2|8 13> (JMRI's callback form)");
  cmd("W 29 6 7 8", "<r 7|8|");
  LCHECK(strstr(out, "<r 7|8|29 6>\n") && node.cv[29] == 6, "<W 29 6 7 8> -> <r 7|8|29 6>");
  cmd("V 8 13", "<v 8 ");
  LCHECK(strstr(out, "<v 8 13>\n") != NULL, "<V 8 13> -> <v 8 13>");
  cmd("V 8 10", "<v 8 ");
  LCHECK(strstr(out, "<v 8 13>\n") != NULL, "<V 8 10> (wrong guess) -> <v 8 13>");
  cmd("V 29 2 1", "<v 29 2 ");
  LCHECK(strstr(out, "<v 29 2 1>\n") != NULL, "<V 29 2 1> -> <v 29 2 1>");
  cmd("V 29 5 1", "<v 29 5 ");
  LCHECK(strstr(out, "<v 29 5 0>\n") != NULL, "<V 29 5 1> (wrong guess) -> <v 29 5 0>");
  node.cv[17] = 0xC4; node.cv[18] = 0xC9;
  cmd("B 29 5 1", "<r 0|0|");
  LCHECK(strstr(out, "<r 0|0|29 5 1>\n") && node.address == 1225, "<B 29 5 1> -> <r 0|0|29 5 1>, the decoder is on 1225");
  cmd("B 29 5 0 4 9", "<r 4|9|");
  LCHECK(strstr(out, "<r 4|9|29 5 0>\n") && node.address == 3, "<B 29 5 0 4 9> -> <r 4|9|29 5 0>, back on 3");
  cmd("W 3 20", "<r 3 ");
  LCHECK(strstr(out, "<r 3 20>\n") && node.cv[3] == 20, "<W 3 20> (acceleration) -> <r 3 20>");
  cmd("R 67", "<v 67 ");
  LCHECK(strstr(out, "<v 67 9>\n") != NULL, "<R 67> (speed table, first entry) -> <v 67 9>");
  cmd("R 50", "<v 50 ");
  LCHECK(strstr(out, "<v 50 -1>\n") != NULL, "<R 50> (a CV the decoder hasn't got) -> <v 50 -1>");
  cmd("W 8 5", "<r 8 ");
  LCHECK(strstr(out, "<r 8 -1>\n") != NULL, "<W 8 5> (read-only) -> <r 8 -1>");
  node_attached = false;
  cmd("R 1", "<v 1 ");
  LCHECK(strstr(out, "<v 1 -1>\n") != NULL, "no decoder on the track -> <v 1 -1>");
  cmd("R", "<r ");
  LCHECK(strstr(out, "<r -1>\n") != NULL, "no decoder: <R> -> <r -1>");
  node_attached = true;
  #undef LCHECK
}

static void station_tests(void) {
  setup();
  out[0] = 0;
  station_command(&st, 0, "R 1");
  station_command(&st, 0, "R 1");
  CHECK(strstr(out, "<X>\n") != NULL, "a second programming command while one runs -> <X>");
  run_until("<v 1 ", 8000);
  CHECK(strstr(out, "<v 1 3>\n") != NULL, "...and the first one still finishes");

  cmd("1 PROG", NULL);
  run_until(NULL, 100);
  cmd("R 1", "<v 1 ");
  CHECK(strstr(out, "<v 1 3>\n") && st.tracks.t[1].on, "PROG already on: read works and it stays on");
  cmd("0 PROG", NULL);

  out[0] = 0;
  station_command(&st, 0, "R 1");
  run_until(NULL, 150);
  station_command(&st, 0, "0 B");
  run_until("<v 1 ", 100);
  CHECK(strstr(out, "<v 1 -1>\n") != NULL, "output switched off in the middle -> <v 1 -1>");

  cmd("1 JOIN", NULL);
  out[0] = 0;
  station_command(&st, 0, "R 1");
  CHECK(strstr(out, "<v 1 -1>\n") != NULL, "JOINed -> -1 at once");
  cmd("0", NULL);

  cmd("= B DC 2", NULL);
  out[0] = 0;
  station_command(&st, 0, "W 3");
  CHECK(strstr(out, "<w -1>\n") != NULL, "no PROG output -> <w -1> at once");
  cmd("= A PROG", NULL);
  cmd("R 1", "<v 1 ");
  // the simulated node is wired to whichever output is PROG (st.prog_track)
  CHECK(strstr(out, "<v 1 3>\n") && st.prog_track == 0, "PROG on output A works the same");
  cmd("= A MAIN", NULL);
  cmd("= B PROG", NULL);

  out[0] = 0;
  station_command(&st, 0, "R 0");
  station_command(&st, 0, "W 1 256");
  station_command(&st, 0, "V 1 9 1");
  station_command(&st, 0, "B 1 2 3");
  station_command(&st, 0, "R x");
  CHECK(!strcmp(out, "<X>\n<X>\n<X>\n<X>\n<X>\n"), "bad arguments -> <X>");

  cmd("R 1", "<v 1 ");
  out[0] = 0;
  station_command(&st, 0, "D PROG");
  CHECK(strstr(out, "<* PROG idle on output B: baseline") && strstr(out, "longest ACK 6 ms"), "<D PROG> shows the last ACK (6 ms)");
  printf("      %s", out);
  out[0] = 0;
  station_command(&st, 0, "D ACK LIMIT 40");
  CHECK(st.prog.ack_ma == 40 && strstr(out, "+40 mA"), "<D ACK LIMIT 40>");
}

int main(void) {
  unit_tests();
  use_current = false; lag_bits = 0;
  loop_tests("ACK pin");
  lag_bits = 96;
  loop_tests("ACK pin, RMT lag 96 bits");
  use_current = true; lag_bits = 0;
  loop_tests("ACK current");
  lag_bits = 96;
  loop_tests("ACK current, RMT lag 96 bits");
  use_current = false; lag_bits = 96;
  station_tests();
  printf(fails ? "\n%d FAILED\n" : "\nall passed\n", fails);
  return fails ? 1 : 0;
}
