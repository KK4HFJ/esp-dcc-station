// dcc_stream.c: see dcc_stream.h. Packet layout (S-9.2): preamble of 1s, a 0 start bit,
// each byte MSB first followed by a 0 (or, after the last byte, a 1 end bit).
#include "dcc_stream.h"

enum { PH_LOAD, PH_PREAMBLE, PH_START, PH_DATA, PH_SEP };

void dcc_stream_init(dcc_stream_t *s, dcc_packet_source_fn source, void *ctx) {
  s->source = source;
  s->ctx = ctx;
  s->phase = PH_LOAD;
  s->packets = 0;
}

static void load(dcc_stream_t *s) {
  if (!s->source || !s->source(s->ctx, &s->pkt, &s->preamble) || s->pkt.len < 2) {
    dcc_idle(&s->pkt);
    s->preamble = DCC_PREAMBLE_MAIN;
  }
  if (s->preamble < 14) s->preamble = 14;
  s->packets++;
  s->count = 0;
  s->byte = 0;
  s->phase = PH_PREAMBLE;
}

int dcc_stream_next_bit(dcc_stream_t *s) {
  for (;;) {
    switch (s->phase) {
      case PH_LOAD:
        load(s);
        continue;
      case PH_PREAMBLE:
        if (s->count++ < s->preamble) return 1;
        s->phase = PH_START;
        continue;
      case PH_START:
        s->phase = PH_DATA;
        s->count = 0;
        return 0;
      case PH_DATA: {
        int bit = (s->pkt.b[s->byte] >> (7 - s->count)) & 1;
        if (++s->count == 8) s->phase = PH_SEP;
        return bit;
      }
      case PH_SEP:
        if (++s->byte < s->pkt.len) {           // another byte follows: separator 0
          s->phase = PH_DATA;
          s->count = 0;
          return 0;
        }
        s->phase = PH_LOAD;                     // packet end bit
        return 1;
    }
  }
}
