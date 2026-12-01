// loco_decoder.h: what a mobile (loco) decoder does with the packets it receives: picks out
// the ones for its address and keeps speed, direction and functions. Plain C, tested on a PC,
// and used by the decoder node (a second ESP32 listening to the station's signal).
//
// Service mode (NMRA S-9.2.3, direct mode): a 0111CCAA AAAAAAAA DDDDDDDD packet counts only right
// after a reset packet or another service packet (otherwise it's a loco packet for short address
// 112-127), and only when two identical ones arrive in a row. The decoder then acts once:
// verify byte, write byte, verify or write a bit. It answers yes with LD_ACK (the node pulses its
// ACK line for 6 ms; a real decoder pulses its motor current). CVs kept: 1 (short address),
// 7 (version), 8 (manufacturer, 13 = DIY), 17/18 (long address), 29 (configuration; bit 5 = use
// the long address). 7 and 8 are read-only; anything else gets no answer, so it reads as -1.
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "dcc_packet.h"

typedef struct {
  uint16_t address;                // 1-127 short, 128-10239 long
  int speed;                       // 0-126
  bool forward;
  bool estop;                      // stopped by an emergency stop (cleared by the next speed)
  uint32_t fmap;                   // F0-F28
  uint32_t packets, for_us;
  // service mode
  uint8_t cv1, cv7, cv8, cv17, cv18, cv29;
  bool sm_ready;                   // the last packet was a reset or a service packet
  dcc_packet_t sm_last;
  uint8_t sm_count;                // identical service packets in a row
  uint32_t sm_packets, sm_acks;
} loco_decoder_t;

#define LD_SPEED     1             // speed, direction or e-stop changed
#define LD_FUNCTIONS 2             // a function changed
#define LD_ACK       4             // service mode: acknowledge (pulse the ACK line)
#define LD_CVS       8             // service mode: a CV was written (save the CVs)

void loco_decoder_init(loco_decoder_t *d, uint16_t address);
// Returns LD_SPEED / LD_FUNCTIONS for what changed (0 if nothing, or not for us).
int loco_decoder_packet(loco_decoder_t *d, const dcc_packet_t *p);

// CV access (-1 = not a CV this decoder has). Setting CV1/17/18/29 changes the active address.
int loco_decoder_cv(const loco_decoder_t *d, uint16_t cv);
bool loco_decoder_set_cv(loco_decoder_t *d, uint16_t cv, uint8_t value);
