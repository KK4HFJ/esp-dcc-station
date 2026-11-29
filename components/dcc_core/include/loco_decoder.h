// loco_decoder.h: what a mobile (loco) decoder does with the packets it receives: picks out
// the ones for its address and keeps speed, direction and functions. Plain C, tested on a PC,
// and used by the decoder node (a second ESP32 listening to the station's signal).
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
} loco_decoder_t;

#define LD_SPEED     1             // speed, direction or e-stop changed
#define LD_FUNCTIONS 2             // a function changed

void loco_decoder_init(loco_decoder_t *d, uint16_t address);
// Returns LD_SPEED / LD_FUNCTIONS for what changed (0 if nothing, or not for us).
int loco_decoder_packet(loco_decoder_t *d, const dcc_packet_t *p);
