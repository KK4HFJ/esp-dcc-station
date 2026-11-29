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

  printf(fails ? "\n%d FAILED\n" : "\nall passed\n", fails);
  return fails ? 1 : 0;
}
