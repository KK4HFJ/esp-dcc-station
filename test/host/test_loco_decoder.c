// Host tests for the loco decoder logic. From test/host:
//   cc -std=c11 -Wall -Wextra -I../../components/dcc_core/include ../../components/dcc_core/*.c
//      test_loco_decoder.c -o test_loco_decoder && ./test_loco_decoder
#include <stdio.h>
#include "loco_decoder.h"
#include "dcc_packet.h"

static int fails;
#define CHECK(c, msg) do { if (c) printf("ok:   %s\n", msg); else { printf("FAIL: %s\n", msg); fails++; } } while (0)

int main(void) {
  loco_decoder_t d;
  dcc_packet_t p;
  loco_decoder_init(&d, 3);

  dcc_speed128(&p, 3, dcc_speed_byte(40, true, false));
  CHECK(loco_decoder_packet(&d, &p) == LD_SPEED && d.speed == 40 && d.forward, "cab 3 step 40 forward");
  CHECK(loco_decoder_packet(&d, &p) == 0, "the same packet again changes nothing");
  dcc_speed128(&p, 4, dcc_speed_byte(99, false, false));
  CHECK(loco_decoder_packet(&d, &p) == 0 && d.speed == 40, "a packet for cab 4 is ignored");
  dcc_speed128(&p, 3, dcc_speed_byte(126, false, false));
  CHECK(loco_decoder_packet(&d, &p) == LD_SPEED && d.speed == 126 && !d.forward, "step 126 reverse");
  dcc_speed128(&p, 3, dcc_speed_byte(5, false, true));
  CHECK(loco_decoder_packet(&d, &p) == LD_SPEED && d.speed == 0 && d.estop, "e-stop for cab 3");
  dcc_speed128(&p, 3, dcc_speed_byte(10, true, false));
  loco_decoder_packet(&d, &p);
  CHECK(!d.estop && d.speed == 10, "the next speed clears the e-stop");
  dcc_estop_all(&p);
  CHECK(loco_decoder_packet(&d, &p) == LD_SPEED && d.estop && d.speed == 0, "broadcast e-stop stops it");
  dcc_reset(&p);
  dcc_speed128(&p, 3, dcc_speed_byte(10, true, false)); loco_decoder_packet(&d, &p);
  dcc_reset(&p);
  CHECK(loco_decoder_packet(&d, &p) == LD_SPEED && d.speed == 0, "reset packet stops it");

  dcc_functions(&p, 3, 0, 0x01);
  CHECK(loco_decoder_packet(&d, &p) == LD_FUNCTIONS && d.fmap == 0x01, "F0 on");
  dcc_functions(&p, 3, 0, 0x01 | 0x04);
  loco_decoder_packet(&d, &p);
  CHECK(d.fmap == 0x05, "F2 on, F0 still on");
  dcc_functions(&p, 3, 1, 1u << 7);
  loco_decoder_packet(&d, &p);
  CHECK(d.fmap == (0x05 | (1u << 7)), "F7 (group F5-F8) on, F0-F4 kept");
  dcc_functions(&p, 3, 3, 1u << 20);
  loco_decoder_packet(&d, &p);
  dcc_functions(&p, 3, 4, 1u << 28);
  loco_decoder_packet(&d, &p);
  CHECK((d.fmap >> 20 & 1) && (d.fmap >> 28 & 1), "F20 and F28");
  dcc_functions(&p, 3, 0, 0);
  loco_decoder_packet(&d, &p);
  CHECK(!(d.fmap & 0x1F) && (d.fmap >> 7 & 1), "F0-F4 off leaves F7");

  loco_decoder_t L;
  loco_decoder_init(&L, 1225);
  dcc_speed128(&p, 1225, dcc_speed_byte(63, true, false));
  CHECK(loco_decoder_packet(&L, &p) == LD_SPEED && L.speed == 63, "long address 1225");
  dcc_speed128(&p, 1226, dcc_speed_byte(1, true, false));
  CHECK(loco_decoder_packet(&L, &p) == 0, "long address 1226 ignored");
  dcc_speed128(&p, 3, dcc_speed_byte(1, true, false));
  CHECK(loco_decoder_packet(&L, &p) == 0, "short address 3 isn't long address 1225");

  // 28-step packet: 01DCSSSS. Step 14 forward: v = 14 + 3 = 17 -> C = 1, SSSS = 8 -> 0x40|0x20|0x10|0x08
  p.b[0] = 3; p.b[1] = 0x78; p.b[2] = p.b[0] ^ p.b[1]; p.len = 3;
  loco_decoder_packet(&d, &p);
  CHECK(d.speed == 63 && d.forward, "28-step packet, step 14 -> 63 of 126");

  dcc_accessory(&p, 1, 0, 1, true);
  dcc_idle(&p);
  CHECK(loco_decoder_packet(&d, &p) == 0, "idle packets ignored");
  p.b[1] ^= 1;
  CHECK(loco_decoder_packet(&d, &p) == 0, "bad checksum ignored");

  // ---- service mode ----
  loco_decoder_t S;
  dcc_packet_t rst, k;
  dcc_reset(&rst);
  loco_decoder_init(&S, 3);
  loco_decoder_packet(&S, &rst);
  dcc_sm_verify_byte(&k, 1, 3);
  CHECK(loco_decoder_packet(&S, &k) == 0, "service: the first verify packet isn't answered yet");
  CHECK(loco_decoder_packet(&S, &k) == LD_ACK, "service: the second identical one: verify CV1 == 3 -> ACK");
  CHECK(loco_decoder_packet(&S, &k) == 0 && loco_decoder_packet(&S, &k) == 0, "service: copies 3, 4 not answered again");
  loco_decoder_packet(&S, &rst);
  dcc_sm_verify_byte(&k, 1, 4);
  loco_decoder_packet(&S, &k);
  CHECK(loco_decoder_packet(&S, &k) == 0, "service: verify CV1 == 4 -> no ACK");
  loco_decoder_packet(&S, &rst);
  dcc_sm_verify_byte(&k, 1, 3);
  loco_decoder_packet(&S, &k);
  CHECK(loco_decoder_packet(&S, &k) == LD_ACK, "service: after a reset the same verify is answered again");

  loco_decoder_t S2;
  loco_decoder_init(&S2, 3);
  dcc_idle(&p); loco_decoder_packet(&S2, &p);
  dcc_sm_verify_byte(&k, 1, 3);
  loco_decoder_packet(&S2, &k);
  CHECK(loco_decoder_packet(&S2, &k) == 0 && S2.sm_packets == 0, "service: not after an idle (it's a loco packet for 112-127)");

  loco_decoder_packet(&S, &rst);
  dcc_sm_write_byte(&k, 1, 5);
  loco_decoder_packet(&S, &k);
  CHECK(loco_decoder_packet(&S, &k) == (LD_ACK | LD_CVS) && S.address == 5 && S.cv[1] == 5, "service: write CV1 = 5 -> ACK, address 5");
  dcc_sm_bit(&k, 29, 5, 0, false);
  loco_decoder_packet(&S, &rst); loco_decoder_packet(&S, &k);
  CHECK(loco_decoder_packet(&S, &k) == LD_ACK, "service: verify CV29 bit 5 == 0 -> ACK");
  dcc_sm_bit(&k, 29, 5, 1, false);
  loco_decoder_packet(&S, &rst); loco_decoder_packet(&S, &k);
  CHECK(loco_decoder_packet(&S, &k) == 0, "service: verify CV29 bit 5 == 1 -> no ACK");
  dcc_sm_write_byte(&k, 17, 0xC4); loco_decoder_packet(&S, &rst); loco_decoder_packet(&S, &k); loco_decoder_packet(&S, &k);
  dcc_sm_write_byte(&k, 18, 0xC9); loco_decoder_packet(&S, &rst); loco_decoder_packet(&S, &k); loco_decoder_packet(&S, &k);
  CHECK(S.address == 5, "service: CV17/18 alone don't change a short-address decoder");
  dcc_sm_bit(&k, 29, 5, 1, true);
  loco_decoder_packet(&S, &rst); loco_decoder_packet(&S, &k);
  CHECK(loco_decoder_packet(&S, &k) == (LD_ACK | LD_CVS) && S.address == 1225 && S.cv[29] == 0x26, "service: CV29 bit 5 set -> long address 1225");
  dcc_speed128(&p, 1225, dcc_speed_byte(20, true, false));
  CHECK(loco_decoder_packet(&S, &p) == LD_SPEED && S.speed == 20, "and it drives on 1225");
  dcc_sm_verify_byte(&k, 8, 13); loco_decoder_packet(&S, &rst); loco_decoder_packet(&S, &k);
  CHECK(loco_decoder_packet(&S, &k) == LD_ACK, "service: CV8 == 13");
  dcc_sm_write_byte(&k, 8, 9); loco_decoder_packet(&S, &rst); loco_decoder_packet(&S, &k);
  CHECK(loco_decoder_packet(&S, &k) == 0 && S.cv[8] == 13, "service: CV8 is read-only (writing 9 refused)");
  dcc_sm_bit(&k, 50, 0, 0, false); loco_decoder_packet(&S, &rst); loco_decoder_packet(&S, &k);
  CHECK(loco_decoder_packet(&S, &k) == 0, "service: an unknown CV is never answered");
  dcc_sm_write_byte(&k, 1, 0); loco_decoder_packet(&S, &rst); loco_decoder_packet(&S, &k);
  CHECK(loco_decoder_packet(&S, &k) == 0 && S.cv[1] == 5, "service: CV1 = 0 refused");

  loco_decoder_t Lg;
  loco_decoder_init(&Lg, 1225);
  CHECK(Lg.cv[17] == 0xC4 && Lg.cv[18] == 0xC9 && (Lg.cv[29] & 0x20), "a long-address decoder starts with CV17/18/29 set");

  // ---- the fake decoder: CVs that change behaviour ----
  loco_decoder_t F;
  loco_decoder_init(&F, 3);
  dcc_sm_write_byte(&k, 8, 8); loco_decoder_packet(&S, &rst); loco_decoder_packet(&S, &k);
  CHECK(loco_decoder_packet(&S, &k) == (LD_ACK | LD_CVS) && S.address == 3 && S.cv[1] == 3 && S.cv[29] == 6,
        "service: writing 8 to CV8 = factory reset (back to address 3)");
  CHECK(loco_decoder_cv(&F, 3) == 0 && loco_decoder_cv(&F, 67) == 9 && loco_decoder_cv(&F, 94) == 255 &&
        loco_decoder_cv(&F, 50) == -1 && loco_decoder_cv(&F, 105) == 0, "defaults: CV3 0, table 9..255, CV50 absent, CV105 present");
  CHECK(loco_decoder_curve(&F, 0) == 0 && loco_decoder_curve(&F, 126) == 1000 && loco_decoder_curve(&F, 63) == 127 * 1000 / 255,
        "default curve: 0 at stop, half at step 63, full at 126");
  loco_decoder_set_cv(&F, 2, 40); loco_decoder_set_cv(&F, 5, 200);
  CHECK(loco_decoder_curve(&F, 1) == 40 * 1000 / 255 && loco_decoder_curve(&F, 126) == 200 * 1000 / 255 &&
        loco_decoder_curve(&F, 63) == 120 * 1000 / 255, "Vstart 40 / Vhigh 200: step 1 = 40, mid = 120, top = 200 (of 255)");
  loco_decoder_set_cv(&F, 6, 60);
  CHECK(loco_decoder_curve(&F, 63) == 60 * 1000 / 255, "Vmid 60 bends the curve at step 63");
  loco_decoder_set_cv(&F, 29, 0x16);              // bit 4: use the table
  loco_decoder_set_cv(&F, 94, 128);
  CHECK(loco_decoder_curve(&F, 126) == 128 * 1000 / 255 && loco_decoder_curve(&F, 1) == 9 * 1000 / 255,
        "CV29 bit 4: speed table CV67-94 used (top = CV94)");
  loco_decoder_init(&F, 3);

  // momentum: CV3 = 10 -> 8.96 s from stop to full (126 steps)
  dcc_speed128(&p, 3, dcc_speed_byte(126, true, false));
  loco_decoder_packet(&F, &p);
  CHECK(loco_decoder_tick(&F, 1) == 1000, "no momentum (CV3 = 0): full output at once");
  loco_decoder_init(&F, 3);
  loco_decoder_set_cv(&F, 3, 10); loco_decoder_set_cv(&F, 4, 5);
  loco_decoder_packet(&F, &p);
  int t = 0, o = 0;
  while (o < 1000 && t < 20000) { o = loco_decoder_tick(&F, 10); t += 10; }
  CHECK(t >= 8900 && t <= 9000, "CV3 = 10: stop to full in 8.96 s");
  printf("      (reached full in %d ms)\n", t);
  dcc_speed128(&p, 3, dcc_speed_byte(0, true, false));
  loco_decoder_packet(&F, &p);
  t = 0;
  while (F.cur > 0 && t < 20000) { loco_decoder_tick(&F, 10); t += 10; }
  CHECK(t >= 4400 && t <= 4500, "CV4 = 5: full to stop in 4.48 s");
  printf("      (stopped in %d ms)\n", t);
  dcc_speed128(&p, 3, dcc_speed_byte(126, true, false));
  loco_decoder_packet(&F, &p);
  for (int i = 0; i < 1000; i++) loco_decoder_tick(&F, 10);   // 10 s: past full speed
  dcc_speed128(&p, 3, dcc_speed_byte(126, false, false));
  loco_decoder_packet(&F, &p);
  int first_neg = -1, zero_at = -1;
  for (t = 10; t <= 20000; t += 10) {
    loco_decoder_tick(&F, 10);
    if (F.cur == 0 && zero_at < 0) zero_at = t;
    if (F.cur < 0) { first_neg = t; break; }
  }
  CHECK(zero_at > 0 && first_neg > zero_at && zero_at >= 4400 && zero_at <= 4500, "a reversal slows to zero first (CV4), then reverses");
  dcc_speed128(&p, 3, dcc_speed_byte(0, true, true));
  loco_decoder_packet(&F, &p);
  CHECK(loco_decoder_tick(&F, 1) == 0, "an e-stop has no momentum");

  loco_decoder_init(&F, 3);
  loco_decoder_set_cv(&F, 29, 0x07);              // bit 0: reversed motor
  dcc_speed128(&p, 3, dcc_speed_byte(126, true, false));
  loco_decoder_packet(&F, &p);
  CHECK(loco_decoder_tick(&F, 1) == -1000, "CV29 bit 0: forward command, motor runs backward");

  // consist: CV19 = 0x80 | 20 (address 20, reversed in the consist)
  loco_decoder_init(&F, 3);
  loco_decoder_set_cv(&F, 19, 0x80 | 20);
  dcc_speed128(&p, 3, dcc_speed_byte(50, true, false));
  CHECK(loco_decoder_packet(&F, &p) == 0 && F.speed == 0, "in a consist, speed to its own address is ignored");
  dcc_speed128(&p, 20, dcc_speed_byte(50, true, false));
  CHECK(loco_decoder_packet(&F, &p) == LD_SPEED && F.speed == 50, "speed to the consist address is followed");
  CHECK(loco_decoder_tick(&F, 1) < 0, "reversed in the consist: the motor runs backward");
  dcc_functions(&p, 20, 0, 1);
  CHECK(loco_decoder_packet(&F, &p) == 0, "functions to the consist address are ignored (no CV21/22)");
  dcc_functions(&p, 3, 0, 1);
  CHECK(loco_decoder_packet(&F, &p) == LD_FUNCTIONS, "functions to its own address still work");

  // operations mode (POM) on the main
  loco_decoder_init(&F, 3);
  dcc_packet_t pm;
  CHECK(dcc_pom_write_byte(&pm, 3, 3, 25) && pm.len == 5 && pm.b[0] == 3 && pm.b[1] == 0xEC && pm.b[2] == 2 && pm.b[3] == 25,
        "POM packet: 03 EC 02 19 (write CV3 = 25)");
  CHECK(loco_decoder_packet(&F, &pm) == 0 && F.cv[3] == 0, "POM: not on the first copy");
  CHECK(loco_decoder_packet(&F, &pm) == LD_CVS && F.cv[3] == 25, "POM: written on the second copy");
  CHECK(loco_decoder_packet(&F, &pm) == 0 && F.pom_writes == 1, "POM: once");
  dcc_pom_write_byte(&pm, 3, 4, 7);
  loco_decoder_packet(&F, &pm);
  dcc_speed128(&p, 3, dcc_speed_byte(10, true, false)); loco_decoder_packet(&F, &p);
  CHECK(loco_decoder_packet(&F, &pm) == 0 && F.cv[4] == 0, "POM: another packet to us in between breaks the pair");
  CHECK(loco_decoder_packet(&F, &pm) == LD_CVS && F.cv[4] == 7, "POM: then two in a row write it");
  dcc_pom_write_byte(&pm, 5, 3, 99);
  loco_decoder_packet(&F, &pm);
  CHECK(loco_decoder_packet(&F, &pm) == 0 && F.cv[3] == 25, "POM to another address is ignored");
  CHECK(dcc_pom_write_bit(&pm, 3, 29, 0, 1) && pm.b[3] == 0xF8, "POM bit packet: 1111DBBB");
  loco_decoder_packet(&F, &pm);
  CHECK(loco_decoder_packet(&F, &pm) == LD_CVS && F.cv[29] == 0x07, "POM: write CV29 bit 0");
  dcc_pom_write_byte(&pm, 1225, 3, 12);
  loco_decoder_t L2; loco_decoder_init(&L2, 1225);
  loco_decoder_packet(&L2, &pm);
  CHECK(loco_decoder_packet(&L2, &pm) == LD_CVS && L2.cv[3] == 12 && pm.len == 6, "POM to a long address");

  printf(fails ? "\n%d FAILED\n" : "\nall passed\n", fails);
  return fails ? 1 : 0;
}
