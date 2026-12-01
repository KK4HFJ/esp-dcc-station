// loco_decoder.c: see loco_decoder.h. NMRA S-9.2 (baseline packets) and S-9.2.1 (extended).
#include "loco_decoder.h"
#include <string.h>

void loco_decoder_init(loco_decoder_t *d, uint16_t address) {
  memset(d, 0, sizeof *d);
  d->address = address;
  d->forward = true;
  d->cv7 = 1;                      // version
  d->cv8 = 13;                     // NMRA manufacturer ID 13: public domain and do-it-yourself
  d->cv29 = 0x06;                  // 28/128 speed steps, analog conversion on
  if (address <= 127) {
    d->cv1 = (uint8_t)address;
    d->cv17 = 0xC0;
    d->cv18 = 0;
  } else {
    d->cv1 = 3;
    d->cv17 = (uint8_t)(0xC0 | (address >> 8));
    d->cv18 = (uint8_t)(address & 0xFF);
    d->cv29 |= 0x20;
  }
}

int loco_decoder_cv(const loco_decoder_t *d, uint16_t cv) {
  switch (cv) {
    case 1: return d->cv1;
    case 7: return d->cv7;
    case 8: return d->cv8;
    case 17: return d->cv17;
    case 18: return d->cv18;
    case 29: return d->cv29;
    default: return -1;
  }
}

bool loco_decoder_set_cv(loco_decoder_t *d, uint16_t cv, uint8_t v) {
  switch (cv) {
    case 1: if (v < 1 || v > 127) return false; d->cv1 = v; break;
    case 17: if (v < 0xC0 || v > 0xE7) return false; d->cv17 = v; break;
    case 18: d->cv18 = v; break;
    case 29: d->cv29 = v; break;
    default: return false;          // 7, 8 read-only; others not kept
  }
  uint16_t a = (d->cv29 & 0x20) ? (uint16_t)(((d->cv17 & 0x3F) << 8) | d->cv18) : d->cv1;
  if (a >= 1 && a <= 10239) d->address = a;
  return true;
}

// 0111CCAA AAAAAAAA DDDDDDDD: CC 01 verify byte, 11 write byte, 10 bit manipulation (111KDBBB)
static int service(loco_decoder_t *d, const dcc_packet_t *p) {
  d->sm_packets++;
  if (dcc_packet_equal(p, &d->sm_last)) { if (d->sm_count < 255) d->sm_count++; }
  else { d->sm_last = *p; d->sm_count = 1; }
  if (d->sm_count != 2) return 0;                              // act once, on the second copy
  const uint8_t *b = p->b;
  uint8_t cc = (b[0] >> 2) & 3, data = b[2];
  uint16_t cv = (uint16_t)((((b[0] & 3) << 8) | b[1]) + 1);
  int v = loco_decoder_cv(d, cv);
  int r = 0;
  if (cc == 1) r = (v >= 0 && v == data) ? LD_ACK : 0;
  else if (cc == 3) r = loco_decoder_set_cv(d, cv, data) ? LD_ACK | LD_CVS : 0;
  else if (cc == 2 && (data & 0xE0) == 0xE0 && v >= 0) {
    int bit = data & 7, val = (data >> 3) & 1;
    if (data & 0x10) {                                         // write the bit
      uint8_t nv = (uint8_t)(val ? (v | (1 << bit)) : (v & ~(1 << bit)));
      r = loco_decoder_set_cv(d, cv, nv) ? LD_ACK | LD_CVS : 0;
    } else r = (((v >> bit) & 1) == val) ? LD_ACK : 0;
  }
  if (r & LD_ACK) d->sm_acks++;
  return r;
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
  bool is_reset = p->len == 3 && b[0] == 0 && b[1] == 0;
  if (p->len == 4 && (b[0] & 0xF0) == 0x70 && d->sm_ready) return service(d, p);
  d->sm_ready = is_reset;          // service mode starts after a reset; anything else ends it
  if (is_reset) d->sm_count = 0;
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
