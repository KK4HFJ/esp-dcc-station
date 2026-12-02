// loco_decoder.c: see loco_decoder.h. NMRA S-9.2 (baseline packets), S-9.2.1 (extended,
// operations-mode CV access), S-9.2.2 (CVs), S-9.2.3 (service mode).
#include "loco_decoder.h"
#include <string.h>

bool loco_decoder_has_cv(uint16_t cv) {
  return (cv >= 1 && cv <= 8) || (cv >= 17 && cv <= 19) || cv == 29 || (cv >= 67 && cv <= 94) || cv == 105 || cv == 106;
}

static void factory(loco_decoder_t *d, uint16_t address) {
  memset(d->cv, 0, sizeof d->cv);
  d->cv[7] = 1;                    // version
  d->cv[8] = 13;                   // NMRA manufacturer ID 13: public domain and do-it-yourself
  d->cv[29] = 0x06;                // 28/128 speed steps, analog conversion on
  if (address <= 127) {
    d->cv[1] = (uint8_t)address;
    d->cv[17] = 0xC0;
  } else {
    d->cv[1] = 3;
    d->cv[17] = (uint8_t)(0xC0 | (address >> 8));
    d->cv[18] = (uint8_t)(address & 0xFF);
    d->cv[29] |= 0x20;
  }
  for (int k = 0; k < 28; k++) d->cv[67 + k] = (uint8_t)(((k + 1) * 255 + 14) / 28);   // straight line
  loco_decoder_apply(d);
}

void loco_decoder_init(loco_decoder_t *d, uint16_t address) {
  memset(d, 0, sizeof *d);
  d->forward = true;
  d->factory_address = address;
  factory(d, address);
}

void loco_decoder_apply(loco_decoder_t *d) {
  uint16_t a = (d->cv[29] & 0x20) ? (uint16_t)(((d->cv[17] & 0x3F) << 8) | d->cv[18]) : d->cv[1];
  if (a >= 1 && a <= 10239) d->address = a;
}

int loco_decoder_cv(const loco_decoder_t *d, uint16_t cv) {
  return loco_decoder_has_cv(cv) ? d->cv[cv] : -1;
}

bool loco_decoder_set_cv(loco_decoder_t *d, uint16_t cv, uint8_t v) {
  if (!loco_decoder_has_cv(cv) || cv == 7) return false;
  if (cv == 8) {                                   // 8 -> factory reset; anything else refused
    if (v != 8) return false;
    factory(d, d->factory_address);
    return true;
  }
  if (cv == 1 && (v < 1 || v > 127)) return false;
  if (cv == 17 && (v < 0xC0 || v > 0xE7)) return false;
  d->cv[cv] = v;
  loco_decoder_apply(d);
  return true;
}

// ---- speed curve and momentum -----------------------------------------------------------
int loco_decoder_curve(const loco_decoder_t *d, int step) {
  if (step <= 0) return 0;
  if (step > 126) step = 126;
  int v;                                           // 0-255
  if (d->cv[29] & 0x10) {                          // the 28-entry table, CV67-94
    int pos = (step - 1) * 27;                     // in 1/125ths of an entry: step 1 -> 0, step 126 -> 27*125
    int k = pos / 125, frac = pos % 125;
    int a = d->cv[67 + k], b = d->cv[67 + (k < 27 ? k + 1 : 27)];
    v = a + (b - a) * frac / 125;
  } else {                                         // three points: Vstart, Vmid, Vhigh
    int lo = d->cv[2];
    int hi = d->cv[5] > 1 ? d->cv[5] : 255;
    int mid = d->cv[6] > 1 ? d->cv[6] : (lo + hi) / 2;
    if (step <= 63) v = lo + (mid - lo) * (step - 1) / 62;            // 1 -> lo, 63 -> mid
    else v = mid + (hi - mid) * (step - 63) / 63;                     // 126 -> hi
  }
  return v * 1000 / 255;
}

// One CV's worth of momentum: milli-steps per ms for a CV value (0 = no momentum).
static int64_t ramp(uint8_t cvval, uint32_t ms) {
  if (!cvval) return INT32_MAX;
  return (int64_t)ms * 126000 / ((int64_t)cvval * 896);   // full scale (126 steps) in CV x 896 ms
}

int loco_decoder_tick(loco_decoder_t *d, uint32_t ms) {
  int32_t target = d->estop ? 0 : (d->forward ? 1 : -1) * d->speed * 1000;
  if (d->estop) d->cur = 0;                        // an emergency stop has no momentum
  int64_t cur = d->cur;
  if (cur != target) {
    bool crossing = (cur > 0 && target < 0) || (cur < 0 && target > 0);
    int64_t goal = crossing ? 0 : target;          // a reversal goes through zero first
    bool slower = (goal >= 0 ? goal : -goal) < (cur >= 0 ? cur : -cur);
    int64_t step = ramp(d->cv[slower ? 4 : 3], ms);
    if (goal > cur) cur = cur + step > goal ? goal : cur + step;
    else cur = cur - step < goal ? goal : cur - step;
    d->cur = (int32_t)cur;
  }
  int step = (int)((d->cur >= 0 ? d->cur : -d->cur) + 999) / 1000;   // any movement is at least step 1
  int o = loco_decoder_curve(d, step);
  bool motor_fwd = d->cur >= 0;
  if (d->cv[29] & 0x01) motor_fwd = !motor_fwd;    // CV29 bit 0: the motor runs the other way
  if (d->by_consist && (d->cv[19] & 0x80)) motor_fwd = !motor_fwd;
  d->out = motor_fwd ? o : -o;
  return d->out;
}

// ---- service mode (programming track) ---------------------------------------------------
// 0111CCAA AAAAAAAA DDDDDDDD: CC 01 verify byte, 11 write byte, 10 bit manipulation (111KDBBB)
static int cv_op(loco_decoder_t *d, uint8_t cc, uint16_t cv, uint8_t data, bool *wrote) {
  int v = loco_decoder_cv(d, cv);
  *wrote = false;
  if (cc == 1) return v >= 0 && v == data;
  if (cc == 3) return *wrote = loco_decoder_set_cv(d, cv, data);
  if (cc == 2 && (data & 0xE0) == 0xE0 && v >= 0) {
    int bit = data & 7, val = (data >> 3) & 1;
    if (data & 0x10) {                             // write the bit
      uint8_t nv = (uint8_t)(val ? (v | (1 << bit)) : (v & ~(1 << bit)));
      return *wrote = loco_decoder_set_cv(d, cv, nv);
    }
    return ((v >> bit) & 1) == val;
  }
  return 0;
}

static int service(loco_decoder_t *d, const dcc_packet_t *p) {
  d->sm_packets++;
  if (dcc_packet_equal(p, &d->sm_last)) { if (d->sm_count < 255) d->sm_count++; }
  else { d->sm_last = *p; d->sm_count = 1; }
  if (d->sm_count != 2) return 0;                  // act once, on the second copy
  const uint8_t *b = p->b;
  bool wrote;
  int yes = cv_op(d, (b[0] >> 2) & 3, (uint16_t)((((b[0] & 3) << 8) | b[1]) + 1), b[2], &wrote);
  if (!yes) return 0;
  d->sm_acks++;
  return LD_ACK | (wrote ? LD_CVS : 0);
}

// ---- operations mode ----------------------------------------------------------------------
static int pom(loco_decoder_t *d, const dcc_packet_t *p, const uint8_t *ins) {
  if (dcc_packet_equal(p, &d->pom_last)) { if (d->pom_count < 255) d->pom_count++; }
  else { d->pom_last = *p; d->pom_count = 1; }
  if (d->pom_count != 2) return 0;
  uint8_t cc = (ins[0] >> 2) & 3;
  if (cc == 1) return 0;                           // verify: answered only by RailCom
  bool wrote;
  cv_op(d, cc, (uint16_t)((((ins[0] & 3) << 8) | ins[1]) + 1), ins[2], &wrote);
  if (!wrote) return 0;
  d->pom_writes++;
  return LD_CVS;
}

// ---- packets -------------------------------------------------------------------------------
static int set_speed(loco_decoder_t *d, int speed, bool fwd, bool estop, bool consist) {
  d->by_consist = consist;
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
  bool broadcast = false, consist = false;
  uint8_t caddr = d->cv[19] & 0x7F;
  if (b[0] == 0) { broadcast = true; i = 1; }
  else if (b[0] <= 127) {
    if (caddr && b[0] == caddr) consist = true;
    else if (b[0] != d->address) return 0;
    i = 1;
  } else if (b[0] >= 192 && b[0] <= 231) {                    // long address
    if (n < 3 || (uint16_t)(((b[0] & 0x3F) << 8) | b[1]) != d->address) return 0;
    i = 2;
  } else return 0;                                             // accessory packets, idles
  if (i >= n) return 0;
  d->for_us++;
  uint8_t ins = b[i];
  bool own = !broadcast && !consist;

  if (own && (ins & 0xF0) == 0xE0 && i + 2 < n) return pom(d, p, &b[i]);   // 1110CCVV: ops mode
  if (own) d->pom_count = 0;       // anything else to us breaks a run of POM copies

  if (broadcast && ins == 0 && n == 2) return set_speed(d, 0, d->forward, false, d->by_consist);   // reset

  bool speed_ok = broadcast || consist || !caddr;  // in a consist, own-address speeds are ignored
  if (ins == 0x3F && i + 1 < n) {                              // 128 speed steps
    if (!speed_ok) return 0;
    uint8_t s = b[i + 1];
    bool fwd = s & 0x80;
    int v = s & 0x7F;
    if (v == 1) return set_speed(d, 0, fwd, true, consist);
    return set_speed(d, v == 0 ? 0 : v - 1, fwd, false, consist);
  }
  if ((ins & 0xC0) == 0x40) {                                  // 01DCSSSS: 28 speed steps
    if (!speed_ok) return 0;
    bool fwd = ins & 0x20;
    int v = ((ins & 0x0F) << 1) | ((ins >> 4) & 1);            // 0-31
    if (v <= 1) return set_speed(d, 0, fwd, false, consist);
    if (v <= 3) return set_speed(d, 0, fwd, true, consist);
    return set_speed(d, ((v - 3) * 126 + 14) / 28, fwd, false, consist);   // step 1-28 -> 1-126
  }
  if (!own) return 0;                                          // functions: own address only
  if ((ins & 0xE0) == 0x80)                                    // 100DDDDD: F0 (bit 4), F1-F4
    return set_bits(d, 0x1F, ((ins >> 4) & 1) | ((uint32_t)(ins & 0x0F) << 1));
  if ((ins & 0xF0) == 0xB0) return set_bits(d, 0x1E0, (uint32_t)(ins & 0x0F) << 5);
  if ((ins & 0xF0) == 0xA0) return set_bits(d, 0x1E00, (uint32_t)(ins & 0x0F) << 9);
  if (ins == 0xDE && i + 1 < n) return set_bits(d, 0x1FE000, (uint32_t)b[i + 1] << 13);
  if (ins == 0xDF && i + 1 < n) return set_bits(d, 0x1FE00000, (uint32_t)b[i + 1] << 21);
  return 0;
}
