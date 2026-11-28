// dcc_stream.h: turns a supply of packets into an endless stream of DCC bits, one bit at
// a time, so the RMT driver can pull exactly as many as it has room for. Pure C, no
// allocation, safe to call from an interrupt as long as the packet source is.
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "dcc_packet.h"

// NMRA S-9.1 half-bit times, microseconds. A "1" is 52-64 us per half, a "0" at least 90.
#define DCC_ONE_HALF_US   58
#define DCC_ZERO_HALF_US 100
#define DCC_PREAMBLE_MAIN 16       // S-9.2 requires at least 14 from a command station
#define DCC_PREAMBLE_PROG 22       // service mode requires at least 20

// Fills *out with the next packet to send and *preamble with its preamble length.
// Returns false if there's nothing to send (an idle packet is sent instead).
typedef bool (*dcc_packet_source_fn)(void *ctx, dcc_packet_t *out, uint8_t *preamble);

typedef struct {
  dcc_packet_source_fn source;
  void *ctx;
  dcc_packet_t pkt;
  uint8_t preamble;
  uint8_t phase;                   // where we are in the packet
  uint8_t count;                   // preamble bits sent, or bit within the byte
  uint8_t byte;                    // which byte
  uint32_t packets;                // packets started
} dcc_stream_t;

void dcc_stream_init(dcc_stream_t *s, dcc_packet_source_fn source, void *ctx);
int dcc_stream_next_bit(dcc_stream_t *s);       // 0 or 1
