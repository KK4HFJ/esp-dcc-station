// test_servo_core.c: the servo node's logic (components/servo_core) on a PC.
// cc -std=c11 -Wall -Wextra -I../../components/servo_core/include ../../components/servo_core/servo_core.c test_servo_core.c
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "servo_core.h"

static int fails, passes;
#define CHECK(c, msg) do { if (c) { passes++; printf("ok   %s\n", msg); } else { fails++; printf("FAIL %s\n", msg); } } while (0)

static int last[SC_MAX_OUTPUTS], calls[SC_MAX_OUTPUTS];
static char logbuf[4096];
static void out(void *ctx, int o, int count) { (void)ctx; last[o] = count; calls[o]++; }
static void lg(void *ctx, const char *line) {
  (void)ctx;
  if (strlen(logbuf) + strlen(line) + 2 < sizeof logbuf) { strcat(logbuf, line); strcat(logbuf, "\n"); }
}
static servo_core_t sc;
static void fresh(uint16_t off_ms) {
  memset(last, -1, sizeof last); memset(calls, 0, sizeof calls); logbuf[0] = 0;
  sc_init(&sc, "layout", 100, 4, off_ms, 100, 500, out, lg, NULL);
}
static void msg(const char *t, const char *p) { sc_message(&sc, t, p); }
static void run(unsigned ms) { for (unsigned t = 0; t < ms; t += SC_FRAME_MS) sc_tick(&sc, SC_FRAME_MS); }
#define SERVO10 "{\"vpin\":100,\"closed\":410,\"thrown\":205,\"profile\":2}"

int main(void) {
  int kind;
  // ---- topics and JSON ----
  CHECK(sc_topic("layout", "layout/turnout/10", &kind) == 10 && kind == 0, "layout/turnout/10 -> id 10, state");
  CHECK(sc_topic("layout", "layout/turnout/10/servo", &kind) == 10 && kind == 1, "layout/turnout/10/servo -> id 10, settings");
  CHECK(sc_topic("layout", "layout/turnout/10/name", &kind) < 0 && sc_topic("layout", "layout/turnout/10/set", &kind) < 0 &&
        sc_topic("layout", "layout/turnout/10/vpin", &kind) < 0 && sc_topic("layout", "layout/turnout/", &kind) < 0 &&
        sc_topic("layout", "layout/turnout/32768", &kind) < 0 && sc_topic("layout", "other/turnout/10", &kind) < 0 &&
        sc_topic("layout", "layoutx/turnout/10", &kind) < 0 && sc_topic("layout", "layout/loco/10", &kind) < 0,
        "not ours: /name, /set, /vpin, no id, over 32767, another prefix, a loco");
  uint16_t v, c, t; uint8_t p;
  CHECK(sc_parse_servo(SERVO10, &v, &c, &t, &p) && v == 100 && c == 410 && t == 205 && p == 2, "the station's /servo JSON");
  CHECK(sc_parse_servo("{ \"profile\" : 3, \"thrown\": 220 ,\"closed\":400,\"vpin\":101 }", &v, &c, &t, &p) &&
        v == 101 && c == 400 && t == 220 && p == 3, "  any order, with spaces");
  CHECK(!sc_parse_servo("{\"vpin\":100,\"closed\":410,\"thrown\":205}", &v, &c, &t, &p) &&
        !sc_parse_servo("{\"vpin\":100,\"closed\":4096,\"thrown\":205,\"profile\":2}", &v, &c, &t, &p) &&
        !sc_parse_servo("{\"vpin\":x,\"closed\":410,\"thrown\":205,\"profile\":2}", &v, &c, &t, &p),
        "  rejected: a key missing, a position over 4095, not a number");
  CHECK(sc_profile_ms(0) == 0 && sc_profile_ms(1) == 500 && sc_profile_ms(2) == 1000 && sc_profile_ms(3) == 2000 &&
        sc_profile_ms(4) == 820 && sc_profile_ms(0x82) == 1000, "profile times: 0, 0.5, 1, 2 s, bounce 0.82 s; 0x80 ignored");

  // ---- after a start: retained settings + state -> an instant move ----
  fresh(500);
  msg("layout/turnout/10/servo", SERVO10);
  run(100);
  CHECK(calls[0] == 0, "settings alone don't move it (state not known yet)");
  msg("layout/turnout/10", "T");
  sc_tick(&sc, SC_FRAME_MS);
  CHECK(last[0] == 205, "state T arrives: first move is instant, straight to thrown (205)");
  fresh(500);
  msg("layout/turnout/10", "C");
  msg("layout/turnout/10/servo", SERVO10);
  sc_tick(&sc, SC_FRAME_MS);
  CHECK(last[0] == 410, "  the other order (state, then settings) works too: closed (410)");

  // ---- profile 2 (medium): 1 s end to end, linear ----
  msg("layout/turnout/10", "T");
  run(500);
  CHECK(abs(last[0] - 307) <= 6, "throw at medium: halfway (~307) after 0.5 s");
  int mono = 1, prev = last[0];
  for (int i = 0; i < 25; i++) { sc_tick(&sc, SC_FRAME_MS); if (last[0] > prev) mono = 0; prev = last[0]; }
  CHECK(mono && last[0] == 205, "  steadily down to 205 at 1 s, never back");
  int n = calls[0];
  run(400);
  CHECK(calls[0] == n, "  holding: no new output calls");
  run(200);
  CHECK(last[0] == 0 && calls[0] == n + 1, "  0.5 s after arriving the pulses stop (out = 0), once");
  run(2000);
  CHECK(calls[0] == n + 1, "  and stay off");

  // ---- reversal halfway: no jump, and half the time ----
  msg("layout/turnout/10", "C");
  run(500);
  int mid = last[0];
  CHECK(abs(mid - 307) <= 6, "close: halfway after 0.5 s");
  msg("layout/turnout/10", "T");
  sc_tick(&sc, SC_FRAME_MS);
  CHECK(abs(last[0] - mid) <= 6, "  thrown again halfway: starts from where the arm is (no jump)");
  run(480);
  CHECK(last[0] == 205, "  and gets back in ~0.5 s (its share of the 1 s)");

  // ---- already there: re-sent state just holds briefly ----
  run(1000);
  n = calls[0];
  msg("layout/turnout/10", "T");
  run(100);
  CHECK(last[0] == 205 && calls[0] == n + 1, "same state again (a reconnect resends it): pulses at 205, no move");
  run(600);
  CHECK(last[0] == 0, "  then off again");

  // ---- the other profiles ----
  msg("layout/turnout/10/servo", "{\"vpin\":100,\"closed\":410,\"thrown\":205,\"profile\":1}");
  msg("layout/turnout/10", "C");
  run(260);
  CHECK(abs(last[0] - 307) <= 12, "fast: halfway at 0.25 s");
  run(260);
  CHECK(last[0] == 410, "  there at 0.5 s");
  msg("layout/turnout/10/servo", "{\"vpin\":100,\"closed\":410,\"thrown\":205,\"profile\":3}");
  msg("layout/turnout/10", "T");
  run(1000);
  CHECK(abs(last[0] - 307) <= 6, "slow: halfway at 1 s");
  run(1000);
  CHECK(last[0] == 205, "  there at 2 s");
  msg("layout/turnout/10/servo", "{\"vpin\":100,\"closed\":410,\"thrown\":205,\"profile\":0}");
  msg("layout/turnout/10", "C");
  sc_tick(&sc, SC_FRAME_MS);
  CHECK(last[0] == 410, "instant: there in one frame");

  // ---- bounce ----
  msg("layout/turnout/10/servo", "{\"vpin\":100,\"closed\":410,\"thrown\":205,\"profile\":4}");
  msg("layout/turnout/10", "T");
  int lo = 9999, hi = -1, back = 0;
  prev = 410;
  for (int i = 0; i < 45; i++) {
    sc_tick(&sc, SC_FRAME_MS);
    if (last[0] > 0) { if (last[0] < lo) lo = last[0]; if (last[0] > hi) hi = last[0]; if (last[0] > prev) back = 1; prev = last[0]; }
  }
  CHECK(lo >= 205 && hi <= 410 && back && last[0] == 205, "bounce: stays between the two positions, rebounds, ends at 205");

  // ---- power stays on with 0x80, or with off_after 0 ----
  msg("layout/turnout/10/servo", "{\"vpin\":100,\"closed\":410,\"thrown\":205,\"profile\":130}");
  msg("layout/turnout/10", "C");
  run(5000);
  CHECK(last[0] == 410, "profile 0x80|2: pulses stay on after the move");
  fresh(0);
  msg("layout/turnout/10/servo", SERVO10); msg("layout/turnout/10", "T");
  run(5000);
  CHECK(last[0] == 205, "off_after 0: pulses stay on");

  // ---- outputs, other nodes' vpins, clamping, two turnouts ----
  fresh(500);
  msg("layout/turnout/11/servo", "{\"vpin\":103,\"closed\":300,\"thrown\":200,\"profile\":0}");
  msg("layout/turnout/11", "T");
  sc_tick(&sc, SC_FRAME_MS);
  CHECK(last[3] == 200 && calls[0] == 0, "vpin 103 drives output 3 (and nothing else)");
  msg("layout/turnout/12/servo", "{\"vpin\":116,\"closed\":300,\"thrown\":200,\"profile\":0}");
  msg("layout/turnout/12", "T");
  run(100);
  int others = 0;
  for (int o = 0; o < SC_MAX_OUTPUTS; o++) if (o != 3) others += calls[o];
  CHECK(others == 0 && strstr(logbuf, "vpin 116 isn't on this node (100-103)"), "vpin 116 (another node's): ignored, and logged");
  msg("layout/turnout/13/servo", "{\"vpin\":101,\"closed\":4000,\"thrown\":20,\"profile\":0}");
  msg("layout/turnout/13", "T");
  sc_tick(&sc, SC_FRAME_MS);
  CHECK(last[1] == 100 && strstr(logbuf, "position 20 is outside 100..500, using 100"), "a position outside 100..500 is clamped, and logged");
  msg("layout/turnout/14/servo", "{\"vpin\":103,\"closed\":350,\"thrown\":250,\"profile\":0}");
  CHECK(strstr(logbuf, "turnouts 11 and 14 both use vpin 103") != NULL, "two turnouts on one vpin: warned");

  // ---- settings change, move to another output, delete ----
  fresh(500);
  msg("layout/turnout/10/servo", SERVO10); msg("layout/turnout/10", "T");
  run(100);
  msg("layout/turnout/10/servo", "{\"vpin\":100,\"closed\":410,\"thrown\":250,\"profile\":2}");
  run(400);
  CHECK(last[0] == 250, "new thrown position while thrown: it moves there (45 of 160 counts: ~0.28 s)");
  msg("layout/turnout/10/servo", "{\"vpin\":102,\"closed\":410,\"thrown\":250,\"profile\":2}");
  sc_tick(&sc, SC_FRAME_MS);
  CHECK(last[0] == 0 && last[2] == 250, "moved to vpin 102: output 0 stops, output 2 jumps to thrown (unknown arm)");
  msg("layout/turnout/10", "");
  msg("layout/turnout/10/servo", "");
  CHECK(last[2] == 0 && sc.nt == 0 && strstr(logbuf, "turnout 10 deleted: output 2 off"), "deleted (empty retained messages): output off, forgotten");
  n = calls[2];
  msg("layout/turnout/10", "T");
  run(100);
  CHECK(calls[2] == n && last[2] == 0, "  a later state with no settings moves nothing");
  msg("layout/turnout/77/servo", "");
  CHECK(sc.nt == 1, "a clear for a turnout it never had: nothing added");
  CHECK(!sc_message(&sc, "layout/power/main", "ON") && !sc_message(&sc, "layout/turnout/10/name", "x"), "other topics: not ours");

  if (fails) printf("\n%d FAILED, %d ok\n", fails, passes); else printf("\nall %d passed\n", passes);
  return fails != 0;
}
