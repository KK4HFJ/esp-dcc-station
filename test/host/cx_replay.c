// cx_replay.c: feed crossing_core a recorded sensor timeline and report what the crossing did.
// Input lines: "<t_ms> <A|I|B> <0|1>", in time order. Output: the state changes with times, and
// for each train, how long the gate had been down when the first car reached the road (I).
// Used by crossing_with_sim.py with the layout simulator's model.
#include <stdio.h>
#include <string.h>
#include "crossing_core.h"

int main(void) {
  crossing_t cx;
  cx_config_t c;
  cx_default_config(&c);
  cx_init(&cx, &c, NULL, NULL);
  cx_link(&cx, true);
  unsigned now = 0, down_at = 0;
  cx_state_t last = CX_IDLE;
  char s;
  unsigned t;
  int v;
  int ok = 1;
  while (scanf("%u %c %d", &t, &s, &v) == 3) {
    while (now + 20 <= t) {
      cx_tick(&cx, 20);
      now += 20;
      if (cx.state != last) {
        printf("%8.2f s  %s\n", now / 1000.0, cx_state_name(cx.state));
        if (cx.state == CX_DOWN) down_at = now;
        last = cx.state;
      }
    }
    int which = s == 'A' ? CX_A : s == 'I' ? CX_I : CX_B;
    if (which == CX_I && v && !cx.covered[CX_I]) {
      if (cx.state == CX_DOWN) printf("%8.2f s  train at the road: gate down %.1f s before\n", t / 1000.0, (t - down_at) / 1000.0);
      else { printf("%8.2f s  train at the road: gate NOT down (%s)\n", t / 1000.0, cx_state_name(cx.state)); ok = 0; }
    }
    cx_sensor(&cx, which, v);
  }
  for (int i = 0; i < 1500; i++) {                 // 30 s more to see it finish
    cx_tick(&cx, 20); now += 20;
    if (cx.state != last) { printf("%8.2f s  %s\n", now / 1000.0, cx_state_name(cx.state)); last = cx.state; }
  }
  printf("end: %s\n", cx_state_name(cx.state));
  return ok && cx.state == CX_IDLE ? 0 : 1;
}
