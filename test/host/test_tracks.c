// Host tests for the track outputs (phase 4): modes, the <=> commands, power per output,
// DC duty from a cab, current reporting and the overload trip. From test/host:
//   cc -std=c11 -Wall -Wextra -I../../components/dcc_core/include -I../../components/dcc_station/include
//      ../../components/dcc_core/*.c ../../components/dcc_station/*.c test_tracks.c -o test_tracks
#include <stdio.h>
#include <string.h>
#include "station.h"
#include "tracks.h"

static int fails;
#define CHECK(c, msg) do { if (c) printf("ok:   %s\n", msg); else { printf("FAIL: %s\n", msg); fails++; } } while (0)

static char outbuf[2048];
static void cap(void *ctx, int c, const char *t) { (void)ctx; (void)c; strncat(outbuf, t, sizeof outbuf - strlen(outbuf) - 1); }
static int saves;
static void saved(void *ctx) { (void)ctx; saves++; }

static const char *cmd(station_t *st, const char *c) {
  outbuf[0] = 0;
  station_command(st, 1, c);
  return outbuf;
}

int main(void) {
  // ---- parsing ----
  track_mode_t m; uint16_t cab;
  CHECK(track_parse("MAIN", NULL, &m, &cab) && m == TRACK_MAIN, "parse MAIN");
  CHECK(track_parse("DC", "2", &m, &cab) && m == TRACK_DC && cab == 2, "parse DC 2");
  CHECK(track_parse("DCX", "7", &m, &cab) && m == TRACK_DCX && cab == 7, "parse DCX 7");
  CHECK(!track_parse("DC", NULL, &m, &cab) && !track_parse("DC", "0", &m, &cab) && !track_parse("MAIN", "3", &m, &cab) &&
        !track_parse("FOO", NULL, &m, &cab), "reject DC without a cab, cab 0, MAIN 3, FOO");
  CHECK(track_parse_text("DC 1", &m, &cab) && m == TRACK_DC && cab == 1 && track_parse_text("NONE", &m, &cab) && m == TRACK_NONE,
        "menuconfig text: \"DC 1\", \"NONE\"");

  static scheduler_t s;
  static station_t st;
  scheduler_init(&s);
  station_io_t io = {cap, NULL, NULL, NULL, NULL, saved, NULL};   // replies only; broadcasts dropped
  station_init(&st, &s, &io, "TEST");

  // ---- defaults, listing ----
  CHECK(!strcmp(cmd(&st, "="), "<= A MAIN>\n<= B PROG>\n"), "<=> lists A MAIN, B PROG (DCC-EX's default)");
  CHECK(!strcmp(cmd(&st, "JG"), "<jG 3000 250>\n"), "<JG>: limits per output");

  // ---- Steve's layout: two DC cabs ----
  cmd(&st, "= A DC 1");
  cmd(&st, "= B DC 2");
  CHECK(saves == 2, "each change of mode is saved");
  CHECK(!strcmp(cmd(&st, "="), "<= A DC 1>\n<= B DC 2>\n"), "<=> now lists A DC 1, B DC 2");
  cmd(&st, "= B DC 2");
  CHECK(saves == 2, "setting the same mode again doesn't save");
  CHECK(!strcmp(cmd(&st, "= C MAIN"), "<X>\n") && !strcmp(cmd(&st, "= A DC"), "<X>\n") && !strcmp(cmd(&st, "= A JUNK"), "<X>\n"),
        "bad output, DC without a cab, unknown mode: <X>");

  // power: DC outputs come on with MAIN
  cmd(&st, "1 MAIN");
  CHECK(st.tracks.t[0].on && st.tracks.t[1].on && st.main_on && !st.prog_on, "<1 MAIN> powers both DC outputs");
  cmd(&st, "0 B");
  CHECK(st.tracks.t[0].on && !st.tracks.t[1].on, "<0 B> switches output B off only");
  cmd(&st, "1 B");
  CHECK(st.tracks.t[1].on, "<1 B> back on");

  // DC duty from the cab
  cmd(&st, "t 1 0 1");
  uint8_t sb; uint32_t fm; bool fwd;
  sched_get(&s, 1, &sb, &fm);
  CHECK(track_dc_duty(&st.tracks, 0, sb, &fwd) == 0 && fwd, "cab 1 at 0: duty 0");
  cmd(&st, "t 1 1 1");
  sched_get(&s, 1, &sb, &fm);
  CHECK(track_dc_duty(&st.tracks, 0, sb, &fwd) == st.tracks.dc_min_pm, "step 1: the start duty");
  cmd(&st, "t 1 126 0");
  sched_get(&s, 1, &sb, &fm);
  CHECK(track_dc_duty(&st.tracks, 0, sb, &fwd) == 1000 && !fwd, "step 126 reverse: full duty, reverse polarity");
  cmd(&st, "t 1 63 1");
  sched_get(&s, 1, &sb, &fm);
  int mid = track_dc_duty(&st.tracks, 0, sb, &fwd);
  CHECK(mid > 550 && mid < 600 && fwd, "step 63: about half way between start and full");
  cmd(&st, "!");
  sched_get(&s, 1, &sb, &fm);
  CHECK(track_dc_duty(&st.tracks, 0, sb, &fwd) == 0, "e-stop: duty 0 at once");
  cmd(&st, "= B DCX 2");
  cmd(&st, "t 2 40 1");
  sched_get(&s, 2, &sb, &fm);
  CHECK(track_dc_duty(&st.tracks, 1, sb, &fwd) > 0 && !fwd, "DCX: forward on the throttle is reverse polarity");
  CHECK(!st.tracks.t[1].on, "changing B's mode switched it off first");

  // ---- current and the trip ----
  tracks_t *ts = &st.tracks;
  ts->limit_ma = 2000;
  cmd(&st, "1 A");
  uint32_t now = 1000;
  st.tracks.t[0].ma = 400;
  CHECK(!strcmp(cmd(&st, "JI"), "<jI 400 0>\n"), "<JI> reports output A's current");
  int ev = TRACK_EV_NONE;
  for (int i = 0; i < 9; i++) ev |= tracks_sample(ts, 0, 2500, false, now++);
  CHECK(ev == TRACK_EV_NONE && track_live(&ts->t[0]), "9 ms over the limit: still on");
  for (int i = 0; i < 2 && ev != TRACK_EV_TRIPPED; i++) ev = tracks_sample(ts, 0, 2500, false, now++);
  CHECK(ev == TRACK_EV_TRIPPED && !track_live(&ts->t[0]), "10 ms over: tripped, output off");
  CHECK(!strcmp(cmd(&st, "JI"), "<jI -1 0>\n"), "<JI> shows -1 (SHORT) while tripped");
  uint32_t t_trip = now;
  ev = TRACK_EV_NONE;
  while (now < t_trip + 999) ev |= tracks_sample(ts, 0, 0, false, now++);
  CHECK(ev == TRACK_EV_NONE && ts->t[0].tripped, "still off just before 1 s");
  while (ev != TRACK_EV_RETRY && now < t_trip + 1100) ev = tracks_sample(ts, 0, 0, false, now++);
  CHECK(ev == TRACK_EV_RETRY && track_live(&ts->t[0]), "retried after 1 s");
  // still shorted: trips again, next wait 2 s, then 4, 8, 16, 16
  uint32_t waits[6];
  for (int k = 0; k < 6; k++) {
    while (tracks_sample(ts, 0, 2500, false, now++) != TRACK_EV_TRIPPED) {}
    uint32_t at = now;
    while (tracks_sample(ts, 0, 2500, false, now++) != TRACK_EV_RETRY) {}
    waits[k] = (now - at + 50) / 1000;
  }
  CHECK(waits[0] == 2 && waits[1] == 4 && waits[2] == 8 && waits[3] == 16 && waits[4] == 16 && waits[5] == 16,
        "a dead short backs off 2, 4, 8, 16, 16, 16 s");
  for (int i = 0; i < 10100; i++) tracks_sample(ts, 0, 300, false, now++);
  while (tracks_sample(ts, 0, 2500, false, now++) != TRACK_EV_TRIPPED) {}
  CHECK(ts->t[0].retry_at - now <= 1000, "after 10 s clean, the back-off starts at 1 s again");
  cmd(&st, "0 A");
  tracks_sample(ts, 0, 0, false, now++);
  CHECK(!ts->t[0].tripped, "switching the output off clears the trip");
  cmd(&st, "1 A");
  for (int i = 0; i < 15; i++) ev = tracks_sample(ts, 0, 0, true, now++);
  CHECK(ts->t[0].tripped, "the driver's fault pin trips it too");

  // PROG limit
  cmd(&st, "= B PROG");
  CHECK(track_limit(ts, 1) == 250, "a PROG output uses the PROG limit");
  CHECK(!strcmp(cmd(&st, "JG"), "<jG 2000 250>\n"), "<JG> follows the modes");
  cmd(&st, "1 JOIN");
  CHECK(st.joined && st.tracks.t[1].on, "<1 JOIN> powers PROG (it then carries MAIN)");
  cmd(&st, "= A NONE");
  cmd(&st, "1");
  CHECK(!st.tracks.t[0].on, "<1> leaves a NONE output off");

  printf(fails ? "\n%d FAILED\n" : "\nall passed\n", fails);
  return fails ? 1 : 0;
}
