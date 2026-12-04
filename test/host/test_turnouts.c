// Host tests for phase 5: turnout definitions (DCC-EX forms), accessories, <E>/<e> and the
// save timing, the NVS blobs, and the roster command. From test/host:
//   cc -std=c11 -Wall -Wextra -I../../components/dcc_core/include -I../../components/dcc_station/include
//      ../../components/dcc_core/*.c ../../components/dcc_station/*.c test_turnouts.c -o test_turnouts
#include <stdio.h>
#include <string.h>
#include "scheduler.h"
#include "station.h"

static int fails;
#define CHECK(c, msg) do { if (c) printf("ok:   %s\n", msg); else { printf("FAIL: %s\n", msg); fails++; } } while (0)

static char outbuf[4096];
static void cap(void *ctx, int c, const char *t) { (void)ctx; (void)c; strncat(outbuf, t, sizeof outbuf - strlen(outbuf) - 1); }
static void capb(void *ctx, const char *t) { (void)ctx; strncat(outbuf, t, sizeof outbuf - strlen(outbuf) - 1); }
static int changed_id = -1, changed_del = -1, changes;
static void tchg(void *ctx, int id, bool del) { (void)ctx; changed_id = id; changed_del = del; changes++; }

static scheduler_t s;
static station_t st;

static const char *cmd(const char *c) { outbuf[0] = 0; station_command(&st, 0, c); return outbuf; }

// The accessory packets the scheduler sends, until it goes back to idles.
typedef struct { uint16_t board; uint8_t port, output; bool on; } acc_t;
static int drain(acc_t *got, int max) {
  int n = 0, idles = 0;
  for (int i = 0; i < 60 && idles < 3; i++) {
    dcc_packet_t p; uint8_t pre;
    scheduler_next(&s, &p, &pre);
    acc_t a;
    if (dcc_accessory_parse(&p, &a.board, &a.port, &a.output, &a.on)) { if (n < max) got[n] = a; n++; idles = 0; }
    else if (p.b[0] == 0xFF) idles++;
  }
  return n;
}

static void fresh(void) {
  scheduler_init(&s);
  station_io_t io = {cap, capb, NULL, NULL, NULL, NULL, tchg};
  station_init(&st, &s, &io, "ESP32-S3");
}

int main(void) {
  fresh();
  acc_t a[16];

  // ---- packets: the parse helper is the encoder's inverse ----
  {
    dcc_packet_t p; uint16_t b; uint8_t port, out; bool on;
    bool all = true;
    for (int board = 0; board <= 511; board += 73)
      for (int k = 0; k < 4; k++)
        for (int o = 0; o < 2; o++) {
          dcc_accessory(&p, (uint16_t)board, (uint8_t)k, (uint8_t)o, k & 1);
          all = all && dcc_accessory_parse(&p, &b, &port, &out, &on) && b == board && port == k && out == o && on == (k & 1);
        }
    CHECK(all, "dcc_accessory_parse() reads back every field dcc_accessory() writes");
    dcc_speed128(&p, 3, 0xA9);
    CHECK(!dcc_accessory_parse(&p, &b, &port, &out, &on), "a speed packet isn't an accessory");
  }

  // ---- define: DCC forms ----
  CHECK(!strcmp(cmd("T 6 DCC 26 1 \"Yard track 3\""), "<O>\n"), "<T 6 DCC 26 1 \"Yard track 3\"> -> <O>");
  CHECK(changed_id == 6 && changed_del == 0, "  and tells main turnout 6 changed (for MQTT)");
  CHECK(!strcmp(cmd("JT 6"), "<jT 6 C \"Yard track 3\">\n"), "  <JT 6> shows the quoted description");
  CHECK(!strcmp(cmd("T 6 X"), "<H 6 DCC 26 1 0>\n<H 6 26 1 0>\n"), "  <T 6 X> -> <H 6 DCC 26 1 0> (+ the old form)");
  CHECK(!strcmp(cmd("T 7 DCC 99"), "<O>\n") && strstr(cmd("T 7 X"), "<H 7 DCC 25 2 0>"),
        "<T 7 DCC 99>: linear 99 = address 25, sub 2 (as DCC-EX: (n-1)/4+1, (n-1)%4)");
  cmd("T 8 DCC 1"); bool l1 = strstr(cmd("T 8 X"), "<H 8 DCC 1 0 0>") != NULL;
  cmd("T 9 DCC 2044"); bool l2 = strstr(cmd("T 9 X"), "<H 9 DCC 511 3 0>") != NULL;
  CHECK(l1 && l2, "linear 1 -> 1/0, linear 2044 -> 511/3");
  CHECK(!strcmp(cmd("T 9 DCC 0"), "<X>\n") && !strcmp(cmd("T 9 DCC 2045"), "<X>\n"), "linear 0 and 2045 -> <X>");
  CHECK(!strcmp(cmd("T 9 DCC 512 0"), "<X>\n") && !strcmp(cmd("T 9 DCC 5 4"), "<X>\n") && !strcmp(cmd("T 9 DCC -1 0"), "<X>\n"),
        "address 512, sub 4, address -1 -> <X>");
  CHECK(!strcmp(cmd("T 40000 DCC 5 0"), "<X>\n") && !strcmp(cmd("T 9 LCN 5"), "<X>\n") && !strcmp(cmd("T 9 DCC 5 0 1 2 3 4 5 6"), "<X>\n"),
        "id over 32767, an unknown kind, too many numbers -> <X>");
  CHECK(!strcmp(cmd("T 20 30 2"), "<O>\n") && strstr(cmd("T 20 X"), "<H 20 DCC 30 2 0>"), "the old <T id addr sub> still defines a DCC turnout");

  // ---- define: SERVO and VPIN ----
  CHECK(!strcmp(cmd("T 10 SERVO 100 205 410 2 \"Crossover\""), "<O>\n"), "<T 10 SERVO 100 205 410 2 \"Crossover\"> -> <O>");
  CHECK(!strcmp(cmd("T 10 X"), "<H 10 SERVO 100 205 410 2 0>\n"), "  <T 10 X> -> <H 10 SERVO vpin thrown closed profile state> (DCC-EX order, as defined)");
  CHECK(!strcmp(cmd("T 11 VPIN 120"), "<O>\n") && !strcmp(cmd("T 11 X"), "<H 11 VPIN 120 0>\n"), "<T 11 VPIN 120> -> <H 11 VPIN 120 0>");
  CHECK(!strcmp(cmd("T 12 101 200 400"), "<O>\n") && !strcmp(cmd("T 12 X"), "<H 12 SERVO 101 200 400 1 0>\n"),
        "the old <T id vpin thrown closed> defines a servo (profile 1)");
  CHECK(!strcmp(cmd("T 13 SERVO 100 205 410"), "<O>\n") && strstr(cmd("T 13 X"), "SERVO 100 205 410 1 0"), "SERVO with no profile: profile 1");
  CHECK(!strcmp(cmd("T 14 SERVO 100 205 410 5"), "<X>\n") && !strcmp(cmd("T 14 SERVO 100 205 4096"), "<X>\n") &&
        !strcmp(cmd("T 14 SERVO 0 205 410"), "<X>\n") && !strcmp(cmd("T 14 VPIN 0"), "<X>\n"),
        "profile 5, position 4096, vpin 0 -> <X>");

  // ---- throw and close ----
  s.qhead = s.qtail = 0;
  CHECK(!strcmp(cmd("T 7 T"), "<H 7 1>\n"), "<T 7 T> broadcasts <H 7 1>");
  int n = drain(a, 16);
  int on = 0, off = 0;
  for (int i = 0; i < n && i < 16; i++) {
    if (a[i].board == 25 && a[i].port == 2 && a[i].output == 1) { if (a[i].on) on++; else off++; }
  }
  CHECK(n == 4 && on == 3 && off == 1, "  DCC: address 25 sub 2 output 1, coil on x3 and off x1");
  CHECK(a[0].on && a[1].on && a[2].on && !a[3].on, "  in that order: on, on, on, off (the coil ends off)");
  // the same with a loco running: its refresh doesn't get between the 'on's and the 'off' either
  sched_set_speed(&s, 3, 0xA9);
  { dcc_packet_t p; uint8_t pre; scheduler_next(&s, &p, &pre); scheduler_next(&s, &p, &pre); }
  cmd("T 7 C");
  {
    int seq[8], k = 0;
    for (int i = 0; i < 8 && k < 8; i++) {
      dcc_packet_t p; uint8_t pre; acc_t x;
      scheduler_next(&s, &p, &pre);
      seq[k++] = dcc_accessory_parse(&p, &x.board, &x.port, &x.output, &x.on) ? (x.on ? 1 : 0) : -1;
    }
    CHECK(seq[0] == 1 && seq[1] == 1 && seq[2] == 1 && seq[3] == 0 && seq[4] == -1, "  with cab 3 running: on, on, on, off, then the refresh");
  }
  sched_forget(&s, 0);
  drain(a, 16);
  CHECK(!strcmp(cmd("T 10 1"), "<H 10 1>\n") && drain(a, 16) == 0, "<T 10 1> (servo): <H 10 1>, and no DCC packet");
  CHECK(!strcmp(cmd("T 11 C"), "<H 11 0>\n") && drain(a, 16) == 0, "<T 11 C> (vpin): <H 11 0>, no DCC packet");
  CHECK(!strcmp(cmd("T 99 T"), "<X>\n") && !strcmp(cmd("T 99 X"), "<X>\n"), "unknown id: throw and examine -> <X>");
  CHECK(!strcmp(cmd("T 7 Q"), "<X>\n"), "a bad state -> <X>");

  // ---- redefine and delete ----
  changes = 0;
  CHECK(!strcmp(cmd("T 10 SERVO 101 220 400 3"), "<O>\n") && !strcmp(cmd("T 10 X"), "<H 10 SERVO 101 220 400 3 1>\n") &&
        strstr(cmd("JT 10"), "\"Crossover\"") && changes == 1,
        "redefining turnout 10 keeps its state (thrown) and its description");
  CHECK(!strcmp(cmd("T 10 DCC 27 0 \"Crossover east\""), "<O>\n") && strstr(cmd("JT 10"), "\"Crossover east\""),
        "  a new description replaces the old one, and the type can change");
  CHECK(!strcmp(cmd("T 6"), "<O>\n") && changed_id == 6 && changed_del == 1, "<T 6> deletes it -> <O>, and tells main");
  CHECK(!strcmp(cmd("T 6"), "<X>\n"), "  again -> <X>");
  CHECK(!strstr(cmd("JT"), " 6 ") && !strstr(cmd("T"), "<H 6 "), "  gone from <JT> and <T>");
  {
    char before[64];
    snprintf(before, sizeof before, "%s", cmd("JT"));
    CHECK(strstr(before, "<jT 1 2 3 4 5 7 8 9 20 10 11 12 13>") != NULL, "the list keeps its order after a delete");
  }

  // ---- accessories ----
  s.qhead = s.qtail = 0;
  CHECK(!strcmp(cmd("a 25 2 1"), ""), "<a 25 2 1>: no reply");
  n = drain(a, 16);
  CHECK(n == 4 && a[0].board == 25 && a[0].port == 2 && a[0].output == 1 && a[0].on && !a[3].on, "  on x3, off x1, to 25/2 output 1");
  cmd("a 99 0");
  n = drain(a, 16);
  CHECK(n == 4 && a[0].board == 25 && a[0].port == 2 && a[0].output == 0, "<a 99 0>: linear 99 = 25/2, output 0");
  cmd("a 25 2 1 1");
  n = drain(a, 16);
  CHECK(n == 3 && a[0].on && a[2].on, "<a 25 2 1 1>: only the 'on' packets");
  cmd("a 25 2 1 0");
  n = drain(a, 16);
  CHECK(n == 1 && !a[0].on, "<a 25 2 1 0>: only the 'off' packet");
  CHECK(!strcmp(cmd("a 512 0 1"), "<X>\n") && !strcmp(cmd("a 0 1"), "<X>\n") && !strcmp(cmd("a 25 2 2"), "<X>\n") &&
        !strcmp(cmd("a 25 2 1 3"), "<X>\n") && !strcmp(cmd("a 25"), "<X>\n"),
        "address 512, linear 0, output 2, on/off 3, too few numbers -> <X>");

  // ---- saving ----
  fresh();
  cmd("T 1 T");
  CHECK(station_take_save(&st, 100000) == 0, "before <E>, throwing a turnout saves nothing (as DCC-EX)");
  CHECK(!strcmp(cmd("E"), "<e 5 0 0>\n"), "<E> -> <e 5 0 0> (5 turnouts, no sensors or outputs)");
  CHECK(station_take_save(&st, 100) == (STATION_SAVE_TURNOUTS | STATION_SAVE_STATES | STATION_SAVE_ROSTER),
        "  and asks main to save turnouts, states and roster at once");
  CHECK(station_take_save(&st, 101) == 0, "  only once");
  cmd("T 2 T");
  CHECK(station_take_save(&st, 1000) == 0 && station_take_save(&st, 2999) == 0, "after <E>, a throw: nothing for 2 s...");
  CHECK(station_take_save(&st, 3000) == STATION_SAVE_STATES, "  then the states (2 s after the change)");
  cmd("T 3 T");
  station_take_save(&st, 5000);
  cmd("T 3 C");
  CHECK(station_take_save(&st, 6500) == 0 && station_take_save(&st, 7999) == 0 && station_take_save(&st, 8600) == STATION_SAVE_STATES,
        "  a second change restarts the 2 s (one save for a burst of throws)");
  cmd("T 3 C");
  CHECK(station_take_save(&st, 20000) == 0, "  setting the state it already has saves nothing");
  CHECK(!strcmp(cmd("e"), "<O>\n") && station_take_save(&st, 20001) == STATION_ERASE, "<e> -> <O>, and asks main to erase");
  cmd("T 4 T");
  CHECK(station_take_save(&st, 30000) == 0, "  after <e>, throws aren't saved");
  CHECK(st.nturnouts == 5, "  <e> leaves the turnouts in use alone (as DCC-EX)");
  CHECK(!strcmp(cmd("E 1"), "<X>\n") && !strcmp(cmd("e 1"), "<X>\n"), "<E 1>, <e 1> -> <X>");

  // ---- NVS blobs ----
  fresh();
  cmd("T 10 SERVO 100 205 410 2 \"Crossover\"");
  cmd("T 7 DCC 99");
  cmd("T 2");
  cmd("T 10 T"); cmd("T 4 T");
  cmd("D ROSTER 4014 \"UP 4014 Big Boy\" \"Headlight/Bell/*Whistle\"");
  static uint8_t tb[4096], sb[512], rb[4096];
  size_t tl = station_pack_turnouts(&st, tb, sizeof tb);
  size_t sl = station_pack_states(&st, sb, sizeof sb);
  size_t rl = station_pack_roster(&st, rb, sizeof rb);
  CHECK(tl > 4 && sl > 4 && rl > 4, "pack: turnouts, states and roster");
  CHECK(station_pack_turnouts(&st, tb, 10) == 0, "pack into a buffer that's too small -> 0");
  static station_t st2;
  {
    scheduler_t s2; scheduler_init(&s2);
    station_io_t io = {cap, capb, NULL, NULL, NULL, NULL, NULL};
    station_init(&st2, &s2, &io, "ESP32-S3");
    bool ok = station_load_turnouts(&st2, tb, tl) && station_load_states(&st2, sb, sl) && station_load_roster(&st2, rb, rl);
    CHECK(ok && st2.turnouts_stored, "load all three into a new station; it counts as saved");
    bool same = st2.nturnouts == st.nturnouts && !memcmp(st2.turnouts, st.turnouts, sizeof st.turnouts[0] * (size_t)st.nturnouts) &&
                st2.nroster == st.nroster && !strcmp(st2.roster[2].name, "UP 4014 Big Boy");
    CHECK(same, "  the same turnouts (types, positions, names, states) and roster");
  }
  {
    // states alone, by id: a state for an id that's gone is ignored
    static station_t st3;
    scheduler_t s3; scheduler_init(&s3);
    station_io_t io = {cap, capb, NULL, NULL, NULL, NULL, NULL};
    station_init(&st3, &s3, &io, "ESP32-S3");
    bool ok = station_load_states(&st3, sb, sl);
    CHECK(ok && st3.turnouts[3].thrown && !st3.turnouts[0].thrown && !st3.turnouts[1].thrown,
          "states load by id (turnout 4 thrown; turnout 10 isn't there and is skipped)");
  }
  {
    uint8_t bad[4096];
    int before = st2.nturnouts;
    memcpy(bad, tb, tl); bad[1] = 9;
    bool r1 = station_load_turnouts(&st2, bad, tl);
    memcpy(bad, tb, tl); bad[2]++;
    bool r2 = station_load_turnouts(&st2, bad, tl);
    bool r3 = station_load_turnouts(&st2, tb, tl - 1);
    bool r4 = station_load_turnouts(&st2, sb, sl);
    bool r5 = station_load_turnouts(&st2, NULL, 0);
    CHECK(!r1 && !r2 && !r3 && !r4 && !r5 && st2.nturnouts == before,
          "another version, another record size, truncated, the wrong blob, none: refused, nothing changed");
  }

  // ---- roster ----
  fresh();
  CHECK(!strcmp(cmd("JR"), "<jR 3 1225>\n"), "the default roster: <jR 3 1225>");
  CHECK(!strcmp(cmd("D ROSTER 4014 \"UP 4014 Big Boy\" \"Headlight/Bell/*Whistle\""), "<O>\n"), "<D ROSTER 4014 \"name\" \"functions\"> -> <O>");
  CHECK(!strcmp(cmd("JR"), "<jR 3 1225 4014>\n"), "  <JR> lists it");
  CHECK(!strcmp(cmd("JR 4014"), "<jR 4014 \"UP 4014 Big Boy\" \"Headlight/Bell/*Whistle\">\n"), "  <JR 4014> gives the name and functions");
  CHECK(!strcmp(cmd("D ROSTER 4014 \"UP 4014\""), "<O>\n") && !strcmp(cmd("JR 4014"), "<jR 4014 \"UP 4014\" \"\">\n") &&
        !strcmp(cmd("JR"), "<jR 3 1225 4014>\n"),
        "  the same cab again replaces it (no functions given: none)");
  CHECK(!strcmp(cmd("D ROSTER 3"), "<O>\n") && !strcmp(cmd("JR"), "<jR 1225 4014>\n") && !strcmp(cmd("D ROSTER 3"), "<X>\n"),
        "<D ROSTER 3> deletes cab 3; again -> <X>");
  CHECK(!strcmp(cmd("D ROSTER 5 \"This name is far too long for the roster\""), "<X>\n"), "a name over 31 characters -> <X>");
  CHECK(!strcmp(cmd("D ROSTER 0 \"x\""), "<X>\n") && !strcmp(cmd("D ROSTER 10240 \"x\""), "<X>\n") &&
        !strcmp(cmd("D ROSTER 5 x"), "<X>\n") && !strcmp(cmd("D ROSTER"), "<X>\n"),
        "cab 0, cab 10240, an unquoted name, no cab -> <X>");
  for (int i = 0; i < 20; i++) { char c[48]; snprintf(c, sizeof c, "D ROSTER %d \"Loco %d\"", 100 + i, i); cmd(c); }
  CHECK(st.nroster == STATION_MAX_ROSTER && !strcmp(cmd("D ROSTER 999 \"one more\""), "<X>\n"), "16 locos at most; the 17th -> <X>");
  CHECK(!strcmp(cmd("D"), "<X>\n"), "<D> alone -> <X> (no crash)");

  // ---- capacity ----
  fresh();
  for (int i = 100; i < 200; i++) { char c[32]; snprintf(c, sizeof c, "T %d DCC %d", i, i); cmd(c); }
  CHECK(st.nturnouts == STATION_MAX_TURNOUTS && !strcmp(cmd("T 500 DCC 5 0"), "<X>\n"), "32 turnouts at most; one more -> <X>");
  CHECK(!strcmp(cmd("T 100 DCC 7 1"), "<O>\n"), "  but redefining one that exists still works");
  {
    uint8_t big[4096];
    CHECK(station_pack_turnouts(&st, big, sizeof big) == 4 + sizeof st.turnouts[0] * STATION_MAX_TURNOUTS,
          "a full list packs into one blob (fits NVS)");
    printf("      (turnout blob %zu bytes, roster blob %zu bytes)\n", 4 + sizeof st.turnouts[0] * STATION_MAX_TURNOUTS,
           4 + sizeof st.roster[0] * STATION_MAX_ROSTER);
  }
  fresh();
  while (st.nturnouts) { char c[16]; snprintf(c, sizeof c, "T %d", (int)st.turnouts[0].id); cmd(c); }
  CHECK(!strcmp(cmd("T"), "<X>\n") && !strcmp(cmd("JT"), "<jT>\n"), "no turnouts: <T> -> <X> (as DCC-EX), <JT> -> <jT>");

  printf(fails ? "\n%d FAILED\n" : "\nall passed\n", fails);
  return fails != 0;
}
