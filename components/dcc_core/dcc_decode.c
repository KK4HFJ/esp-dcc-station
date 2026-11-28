// dcc_decode.c: see dcc_decode.h.
//
// Each half-bit is classed as a "1" half or a "0" half by its length. Two halves of the same
// class make a bit. A decoder on the rails can't tell which edge starts a bit, so if two
// neighbouring halves disagree the first one is dropped and pairing restarts: in a preamble
// of 1s that costs nothing, and the 0 start bit puts it back in step.
//
// Then: at least 10 one-bits of preamble, a 0 start bit, bytes of 8 bits each followed by a
// 0 (more to come) or a 1 (end), and the XOR of all bytes must be 0.
#include "dcc_decode.h"
#include <string.h>

enum { ST_PREAMBLE, ST_BYTE, ST_SEP };
#define MIN_PREAMBLE 10

void dcc_decode_reset_stats(dcc_decoder_t *d) {
  d->halves = d->bad_halves = d->bits_one = d->bits_zero = d->mispaired = 0;
  d->packets_ok = d->checksum_errors = d->framing_errors = 0;
  d->one_lo = d->zero_lo = 0xFFFF;
  d->one_hi = d->zero_hi = 0;
}

void dcc_decode_init(dcc_decoder_t *d, dcc_packet_fn on_packet, void *ctx) {
  memset(d, 0, sizeof *d);
  d->one_min = 52; d->one_max = 64;
  d->zero_min = 90; d->zero_max = 10000;
  d->on_packet = on_packet;
  d->ctx = ctx;
  d->pending = -1;
  dcc_decode_reset_stats(d);
}

// Errors only count once locked on, and not while re-syncing after a restart.
#define COUNTING(d) ((d)->synced && !(d)->resync)

void dcc_decode_restart(dcc_decoder_t *d) {
  d->pending = -1;
  d->state = ST_PREAMBLE;
  d->ones = 0;
  d->resync = true;
}

static void framing(dcc_decoder_t *d) {
  if (COUNTING(d)) d->framing_errors++;
  d->state = ST_PREAMBLE;
  d->ones = 0;
}

static void bit(dcc_decoder_t *d, int b) {
  if (COUNTING(d)) { if (b) d->bits_one++; else d->bits_zero++; }
  switch (d->state) {
    case ST_PREAMBLE:
      if (b) { if (d->ones < 255) d->ones++; return; }
      if (d->ones >= MIN_PREAMBLE) {          // start bit
        d->state = ST_BYTE;
        d->bits = 0;
        d->cur = 0;
        d->nbytes = 0;
      }
      d->ones = 0;
      return;
    case ST_BYTE:
      d->cur = (uint8_t)((d->cur << 1) | b);
      if (++d->bits == 8) {
        if (d->nbytes >= DCC_MAX_BYTES) { framing(d); return; }
        d->pkt.b[d->nbytes++] = d->cur;
        d->state = ST_SEP;
      }
      return;
    case ST_SEP:
      if (b == 0) {                           // another byte follows
        d->state = ST_BYTE;
        d->bits = 0;
        d->cur = 0;
        return;
      }
      // end bit: it also counts as the first 1 of the next preamble
      d->state = ST_PREAMBLE;
      d->ones = 1;
      if (d->nbytes < 3) { framing(d); d->ones = 1; return; }
      if (dcc_xor(d->pkt.b, d->nbytes) != 0) {
        if (COUNTING(d)) d->checksum_errors++;
        return;
      }
      d->pkt.len = d->nbytes;
      if (!d->synced) { d->synced = true; dcc_decode_reset_stats(d); }
      d->resync = false;
      d->packets_ok++;
      if (d->on_packet) d->on_packet(d->ctx, &d->pkt);
      return;
  }
}

void dcc_decode_half(dcc_decoder_t *d, uint32_t us) {
  int cls;
  if (us >= d->one_min && us <= d->one_max) cls = 1;
  else if (us >= d->zero_min && us <= d->zero_max) cls = 0;
  else cls = -1;

  if (COUNTING(d)) {
    d->halves++;
    if (cls == 1) { if (us < d->one_lo) d->one_lo = (uint16_t)us; if (us > d->one_hi) d->one_hi = (uint16_t)us; }
    if (cls == 0) { if (us < d->zero_lo) d->zero_lo = (uint16_t)us; if (us > d->zero_hi) d->zero_hi = (uint16_t)us; }
  }
  if (cls < 0) {                              // not a DCC half-bit at all
    if (COUNTING(d)) d->bad_halves++;
    d->pending = -1;
    framing(d);
    return;
  }
  if (d->pending < 0) { d->pending = (int8_t)cls; return; }
  if (d->pending == cls) {
    d->pending = -1;
    bit(d, cls);
    return;
  }
  if (COUNTING(d) && d->state != ST_PREAMBLE) d->mispaired++;
  d->pending = (int8_t)cls;                   // out of step: drop the older half
}
