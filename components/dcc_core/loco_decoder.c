// loco_decoder.c: see loco_decoder.h. NMRA S-9.2 (baseline packets) and S-9.2.1 (extended).
#include "loco_decoder.h"
#include <string.h>

void loco_decoder_init(loco_decoder_t *d, uint16_t address) {
  memset(d, 0, sizeof *d);
  d->address = address;
  d->forward = true;
}

static int set_speed(loco_decoder_t *d, int speed, bool fwd, bool estop) {
  if (d->speed == speed && d->forward == fwd && d->estop == estop) return 0;
  d->speed = speed;
  d->forward = fwd;
  d->estop = estop;
  return LD_SPEED;
}

static int set_bits(loco_decoder_t *d, uint32_t mask, uint32_t bits) {
  uint32_t f = (d->fmap & ~mask) | (bits & mask);
  if (f == d->fmap) return 0;
  d->fmap = f;
  return LD_FUNCTIONS;
}

int loco_decoder_packet(loco_decoder_t *d, const dcc_packet_t *p) {
  if (p->len < 3 || dcc_xor(p->b, p->len) != 0) return 0;
  d->packets++;
  const uint8_t *b = p->b;
  int n = p->len - 1;              // bytes before the XOR byte
  int i;                           // index of the instruction byte
  bool broadcast = false;
  if (b[0] == 0) { broadcast = true; i = 1; }
  else if (b[0] <= 127) { if (b[0] != d->address) return 0; i = 1; }
  else if (b[0] >= 192 && b[0] <= 231) {                      // long address
    if (n < 3 || (uint16_t)(((b[0] & 0x3F) << 8) | b[1]) != d->address) return 0;
    i = 2;
  } else return 0;                                             // accessory packets, idles
  if (i >= n) return 0;
  d->for_us++;
  uint8_t ins = b[i];

  if (broadcast && ins == 0 && n == 2) return set_speed(d, 0, d->forward, false);   // reset packet

  if (ins == 0x3F && i + 1 < n) {                              // 128 speed steps
    uint8_t s = b[i + 1];
    bool fwd = s & 0x80;
    int v = s & 0x7F;
    if (v == 1) return set_speed(d, 0, fwd, true);
    return set_speed(d, v == 0 ? 0 : v - 1, fwd, false);
  }
  if ((ins & 0xC0) == 0x40) {                                  // 01DCSSSS: 28 speed steps
    bool fwd = ins & 0x20;
    int v = ((ins & 0x0F) << 1) | ((ins >> 4) & 1);            // 0-31
    if (v <= 1) return set_speed(d, 0, fwd, false);
    if (v <= 3) return set_speed(d, 0, fwd, true);
    return set_speed(d, ((v - 3) * 126 + 14) / 28, fwd, false);   // step 1-28 -> 1-126
  }
  if (broadcast) return 0;                                     // functions are never broadcast here
  if ((ins & 0xE0) == 0x80)                                    // 100DDDDD: F0 (bit 4), F1-F4
    return set_bits(d, 0x1F, ((ins >> 4) & 1) | ((uint32_t)(ins & 0x0F) << 1));
  if ((ins & 0xF0) == 0xB0) return set_bits(d, 0x1E0, (uint32_t)(ins & 0x0F) << 5);
  if ((ins & 0xF0) == 0xA0) return set_bits(d, 0x1E00, (uint32_t)(ins & 0x0F) << 9);
  if (ins == 0xDE && i + 1 < n) return set_bits(d, 0x1FE000, (uint32_t)b[i + 1] << 13);
  if (ins == 0xDF && i + 1 < n) return set_bits(d, 0x1FE00000, (uint32_t)b[i + 1] << 21);
  return 0;
}
