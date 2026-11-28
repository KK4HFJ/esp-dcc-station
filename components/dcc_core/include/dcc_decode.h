// dcc_decode.h: a DCC decoder fed with the time between signal edges. Used by the
// station's loopback self-test (checking its own output) and by the decoder node (a second
// ESP32 listening at logic level). Pure C, safe in an interrupt.
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "dcc_packet.h"

typedef void (*dcc_packet_fn)(void *ctx, const dcc_packet_t *p);

typedef struct {
  // what counts as a valid half-bit when *receiving* (NMRA S-9.1 decoder limits)
  uint16_t one_min, one_max;       // 52-64 us
  uint16_t zero_min, zero_max;     // 90-10000 us

  dcc_packet_fn on_packet;
  void *ctx;

  // decoder state
  int8_t pending;                  // class of an unpaired half (-1 none, 0 zero, 1 one)
  uint8_t state, ones, bits, nbytes;
  uint8_t cur;
  dcc_packet_t pkt;
  bool synced;                     // a good packet has been seen: stats count from here
  bool resync;                     // picked up mid-stream again: no errors counted until the next good packet

  // statistics (since sync)
  uint32_t halves, bad_halves, bits_one, bits_zero, mispaired;
  uint32_t packets_ok, checksum_errors, framing_errors;
  uint16_t one_lo, one_hi, zero_lo, zero_hi;   // shortest/longest half seen of each kind
} dcc_decoder_t;

void dcc_decode_init(dcc_decoder_t *d, dcc_packet_fn on_packet, void *ctx);
void dcc_decode_reset_stats(dcc_decoder_t *d);
// The signal is about to be picked up again from an unknown point (a new capture): drop any
// half-received packet and don't count errors until the next good packet. Stats are kept.
void dcc_decode_restart(dcc_decoder_t *d);
// Feed the length of one constant-level stretch of the signal, in microseconds.
void dcc_decode_half(dcc_decoder_t *d, uint32_t us);
