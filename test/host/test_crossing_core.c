// test_crossing_core.c: the grade crossing's logic (components/crossing_core) on a PC.
// cc -std=c11 -Wall -Wextra -I../../components/crossing_core/include ../../components/crossing_core/crossing_core.c test_crossing_core.c
#include <stdio.h>
#include <string.h>
#include "crossing_core.h"

static int fails, passes;
#define CHECK(c, msg) do { if (c) { passes++; printf("ok   %s\n", msg); } else { fails++; printf("FAIL %s\n", msg); } } while (0)

static char logbuf[8192];
static void lg(void *ctx, const char *line) {
  (void)ctx;
  if (strlen(logbuf) + strlen(line) + 2 < sizeof logbuf) { strcat(logbuf, line); strcat(logbuf, "\n"); }
}
static crossing_t cx;
static cx_config_t cfg;
static void fresh(void) {
  logbuf[0] = 0;
  cx_default_config(&cfg);
  cx_init(&cx, &cfg, lg, NULL);
  cx_link(&cx, true);
}
static void run(unsigned ms) { for (unsigned t = 0; t < ms; t += 20) cx_tick(&cx, 20); }
// A train of `cars` cars passing a sensor: each car covers it for car_ms, then a gap of gap_ms.
static void pass(int s, int cars, unsigned car_ms, unsigned gap_ms) {
  for (int c = 0; c < cars; c++) {
    cx_sensor(&cx, s, true); run(car_ms);
    cx_sensor(&cx, s, false); if (c < cars - 1) run(gap_ms);
  }
}
// Time (ms) until the state becomes st, or -1 within limit.
static int until(cx_state_t st, unsigned limit) {
  for (unsigned t = 0; t <= limit; t += 20) { if (cx.state == st) return (int)t; cx_tick(&cx, 20); }
  return -1;
}

int main(void) {
  // ---- parsing ----
  cx_mode_t m;
  CHECK(cx_parse_mode("ON", &m) && m == CX_ON && cx_parse_mode("off", &m) && m == CX_OFF &&
        cx_parse_mode("Auto", &m) && m == CX_AUTO && !cx_parse_mode("maybe", &m), "modes AUTO/ON/OFF, any case");
  CHECK(cx_parse_sensor("{\"covered\":true,\"t_ms\":12.5}") == 1 && cx_parse_sensor("{\"covered\": false}") == 0 &&
        cx_parse_sensor("1") == 1 && cx_parse_sensor("0") == 0 && cx_parse_sensor("{\"x\":1}") == -1,
        "sensor payloads: the simulator's JSON, 1/0; anything else unreadable");

  // ---- flash rate and the legal range ----
  fresh();
  cx_set_mode(&cx, CX_ON);
  int l_on = 0, r_on = 0, both = 0, edges = 0; bool prev = false;
  for (int i = 0; i < 3000; i++) {             // 60 s
    cx_tick(&cx, 20);
    l_on += cx.out.lamp_l; r_on += cx.out.lamp_r; both += cx.out.lamp_l && cx.out.lamp_r;
    if (cx.out.lamp_l && !prev) edges++;
    prev = cx.out.lamp_l;
  }
  CHECK(edges >= 44 && edges <= 46, "45 flashes per minute per lamp (default)");
  CHECK(both == 0 && l_on > 1400 && r_on > 1400 && (l_on - r_on < 40 && r_on - l_on < 40),
        "lamps alternate, never both on, about equal on-time");
  CHECK(cx.out.tip, "gate tip light steady while active");
  cfg.flashes_per_min = 100; cx_init(&cx, &cfg, NULL, NULL);
  CHECK(cx.cfg.flashes_per_min == 65, "a rate over 65 is held to 65");
  cfg.flashes_per_min = 10; cx_init(&cx, &cfg, NULL, NULL);
  CHECK(cx.cfg.flashes_per_min == 35, "a rate under 35 is held to 35");
  cfg.gate_delay_ms = 1000; cx_init(&cx, &cfg, NULL, NULL);
  CHECK(cx.cfg.gate_delay_ms == 3000, "a gate delay under 3 s is held to 3 s");

  // ---- a train from side a: A, then I, then B ----
  fresh();
  run(1000);
  CHECK(cx.state == CX_IDLE && cx.out.gate == 0 && !cx.out.lamp_l && !cx.out.bell,
        "idle: lamps and bell off, gate pulses off after the start");
  cx_sensor(&cx, CX_A, true);
  cx_tick(&cx, 20);
  CHECK(cx.state == CX_FLASHING && cx.out.gate == cfg.gate_up, "A covered: flashing at once, gate still up");
  int t_low = until(CX_LOWERING, 5000);
  CHECK(t_low >= 2900 && t_low <= 3000, "gate starts down 3 s after the lamps");
  int t_down = until(CX_DOWN, 8000);
  CHECK(t_down >= 3900 && t_down <= 4100 && cx.out.gate == cfg.gate_down, "gate down in 4 s");
  pass(CX_A, 5, 400, 150);                     // the rest of the train passes A
  pass(CX_I, 5, 400, 150);                     // ... and the road, with gaps between cars
  CHECK(cx.state == CX_DOWN, "gaps between cars at I (150 ms) don't raise the gate");
  int t_up = until(CX_RAISING, 3000);
  CHECK(t_up >= 1900 && t_up <= 2100, "I clear for 2 s: the train is off the road, gate rising");
  CHECK(cx.out.lamp_l || cx.out.lamp_r, "lamps keep flashing while the gate rises");
  pass(CX_B, 5, 400, 150);                     // the train leaves past B
  int t_idle = until(CX_IDLE, 8000);
  CHECK(t_idle >= 0 && !cx.out.lamp_l && !cx.out.lamp_r && !cx.out.tip && !cx.out.bell,
        "gate up, then lamps, tip light and bell off");
  run(3000);
  CHECK(cx.state == CX_IDLE && !cx.lockout[CX_B], "the departing train at B didn't start it again; B unlocked");
  CHECK(strstr(logbuf, "train detected at A") && strstr(logbuf, "train off the road"), "logged: detected at A, off the road");

  // ---- the other way: B, I, A ----
  fresh();
  cx_sensor(&cx, CX_B, true); run(400); cx_sensor(&cx, CX_B, false);
  CHECK(cx.state == CX_FLASHING && cx.entry == CX_B, "B covered: active, entry B");
  run(8000);
  pass(CX_I, 4, 400, 150);
  until(CX_RAISING, 3000);
  pass(CX_A, 4, 400, 150);
  until(CX_IDLE, 8000);
  run(3000);
  CHECK(cx.state == CX_IDLE, "westbound: A ignored as the train leaves");

  // ---- a short train: clear of the road before it reaches the far sensor ----
  fresh();
  pass(CX_A, 1, 400, 0);
  run(9000);
  pass(CX_I, 1, 400, 0);
  until(CX_IDLE, 15000);
  run(4000);                                   // still travelling toward B
  pass(CX_B, 1, 400, 0);
  run(500);
  CHECK(cx.state == CX_IDLE, "a short train reaching B after the gate is up: still ignored");
  run(3000);
  cx_sensor(&cx, CX_B, true); cx_tick(&cx, 20);
  CHECK(cx.state == CX_FLASHING, "once it has passed B, the next train at B starts it");

  // ---- a slow train: gaps longer than clear_ms (the tuning the book explains) ----
  fresh();
  pass(CX_A, 1, 400, 0);
  run(9000);
  cx_sensor(&cx, CX_I, true); run(600); cx_sensor(&cx, CX_I, false); run(2500);
  CHECK(cx.state == CX_RAISING, "a 2.5 s gap between cars at I reads as clear: raise clear_ms for slow trains");
  cx_sensor(&cx, CX_I, true); cx_tick(&cx, 20);
  CHECK(cx.state == CX_LOWERING && cx.entry == CX_I, "the next car at I brings it down again at once (no new 3 s)");

  // ---- a train that stops short of the road ----
  fresh();
  cx_sensor(&cx, CX_A, true); run(500);        // stops with a car over A
  int t_rel = until(CX_RAISING, 70000);
  CHECK(t_rel >= 58000 && t_rel <= 60100, "nothing at the road in 60 s: released, gate up");
  until(CX_IDLE, 8000);
  CHECK(strstr(logbuf, "released: nothing reached the road in 60 s") != NULL, "  and logged");
  cx_sensor(&cx, CX_I, true); cx_tick(&cx, 20);
  CHECK(cx.state == CX_FLASHING, "  when it moves on and reaches I, it starts again");

  // ---- started with a car on the road (after a restart) ----
  fresh();
  cx_sensor(&cx, CX_I, true); cx_tick(&cx, 20);
  CHECK(cx.state == CX_FLASHING && cx.entry == CX_I && cx.lockout[CX_A] && cx.lockout[CX_B],
        "I covered from idle: active at once; both approaches locked (direction unknown)");

  // ---- re-activated while rising ----
  fresh();
  pass(CX_A, 1, 400, 0); run(9000); pass(CX_I, 1, 400, 0);
  until(CX_RAISING, 3000); run(2000);
  int mid = cx.out.gate;
  cx_set_mode(&cx, CX_ON); cx_tick(&cx, 20);
  CHECK(cx.state == CX_LOWERING && mid > cfg.gate_up && mid < cfg.gate_down && cx.out.gate >= mid - 2,
        "re-activated while rising: down again from where the arm is, no new 3 s");

  // ---- modes ----
  fresh();
  cx_set_mode(&cx, CX_ON); run(10000);
  CHECK(cx.state == CX_DOWN, "ON: lamps, then gate down with no train");
  cx_set_mode(&cx, CX_AUTO); run(7000);
  CHECK(cx.state == CX_IDLE, "AUTO with no train: back to idle");
  cx_set_mode(&cx, CX_OFF);
  cx_sensor(&cx, CX_A, true); run(1000);
  CHECK(cx.state == CX_IDLE, "OFF: a train at A does nothing (maintenance)");
  cx_set_mode(&cx, CX_AUTO); cx_tick(&cx, 20);
  CHECK(cx.state == CX_FLASHING, "back to AUTO with that train still at A: active at once (detection kept running)");

  // ---- fail-safe ----
  fresh();
  cx_link(&cx, false);
  run(29000);
  CHECK(cx.state == CX_IDLE, "MQTT lost 29 s: nothing yet");
  run(1100);
  CHECK(cx.state == CX_FLASHING && strstr(logbuf, "fail-safe: no MQTT for 30 s"), "30 s: fail-safe, lamps on");
  run(10000);
  CHECK(cx.state == CX_DOWN, "  and the gate goes down");
  cx_link(&cx, true); run(7000);
  CHECK(cx.state == CX_IDLE && strstr(logbuf, "MQTT back"), "MQTT back, no train: gate up, lamps off");
  fresh(); cx_init(&cx, &cfg, lg, NULL);       // never connected since the start
  run(31000);
  CHECK(cx.state != CX_IDLE, "no MQTT at all since the start: fail-safe too");
  cfg.failsafe_ms = 0; cx_init(&cx, &cfg, NULL, NULL);
  run(40000);
  CHECK(cx.state == CX_IDLE, "failsafe_ms 0: off");

  // ---- bell ----
  fresh();
  cx_set_mode(&cx, CX_ON);
  int strikes = 0; bool pb = false;
  for (int i = 0; i < 150; i++) { cx_tick(&cx, 20); if (cx.out.bell && !pb) strikes++; pb = cx.out.bell; }
  CHECK(strikes >= 9 && strikes <= 11, "bell: one strike every 300 ms");
  cfg.bell_quiet_when_down = true; cx_init(&cx, &cfg, NULL, NULL); cx_link(&cx, true);
  cx_set_mode(&cx, CX_ON); run(10000);
  int rang = 0;
  for (int i = 0; i < 100; i++) { cx_tick(&cx, 20); rang += cx.out.bell; }
  CHECK(cx.state == CX_DOWN && rang == 0, "bell_quiet_when_down: silent once the gate is down");

  // ---- stuck sensor ----
  fresh();
  cfg.stuck_ms = 5000; cx_init(&cx, &cfg, lg, NULL); cx_link(&cx, true);
  cx_sensor(&cx, CX_B, true); run(6000);
  CHECK(strstr(logbuf, "sensor B covered for") != NULL, "a sensor covered too long is reported");

  if (fails) printf("\n%d FAILED, %d ok\n", fails, passes); else printf("\nall %d passed\n", passes);
  return fails != 0;
}
