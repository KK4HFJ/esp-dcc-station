// loco_decoder.h: a mobile (loco) decoder in plain C, tested on a PC and run by the decoder node
// (a second ESP32 listening to the station's signal) as a "fake decoder" to test against when
// there's no real decoder on the bench. It does what a real one does with NMRA S-9.2, S-9.2.1,
// S-9.2.2 and S-9.2.3, short of the motor driver and sound:
//
// - Address: short (CV1) or long (CV17/18 when CV29 bit 5 is set). Consist address CV19 (bits 0-6,
//   bit 7 = reversed in the consist): while it's set, speed and direction come from the consist
//   address and speed packets to the loco's own address are ignored; functions stay on its own.
// - Speed: 128 and 28 steps, e-stop (own and broadcast). Motor output from loco_decoder_tick():
//   momentum from CV3 (acceleration) and CV4 (deceleration), each step taking CV x 0.896 s / 126
//   (so CV3 = 10 means about 9 s from stop to full); the curve from CV2 (Vstart), CV6 (Vmid),
//   CV5 (Vhigh) (0 = default), or the 28-entry speed table CV67-94 when CV29 bit 4 is set.
//   CV29 bit 0 reverses the motor. A reversal slows to zero (CV4) before speeding up (CV3).
// - Functions F0-F28.
// - Service mode (programming track, S-9.2.3 direct mode): a 0111CCAA AAAAAAAA DDDDDDDD packet
//   counts only right after a reset packet or another service packet (otherwise it's a loco packet
//   for short address 112-127), and only when two identical ones arrive in a row. Verify byte,
//   write byte, verify or write a bit. A yes is LD_ACK: the node pulses its ACK line for 6 ms (a
//   real decoder pulses its motor current).
// - Operations mode on the main (POM, S-9.2.1 long form 1110CCVV VVVVVVVV DDDDDDDD, to this
//   loco's own address): write byte or write bit, on the second identical copy in a row. No answer
//   (that needs RailCom).
// - CVs kept: 1-8, 17-19, 29, 67-94, 105-106. 7 (version) and 8 (manufacturer: 13 = DIY) are
//   read-only, except that writing 8 to CV8 resets every CV to the factory values (as most
//   decoders do). Any other CV has no answer, so it reads as -1.
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "dcc_packet.h"

#define LD_NCV 257                 // cv[1]..cv[256]; cv[0] unused

typedef struct {
  uint16_t address;                // active: 1-127 short, 128-10239 long
  uint16_t factory_address;        // what a CV8 reset goes back to
  int speed;                       // commanded step, 0-126
  bool forward;                    // commanded direction
  bool estop;                      // stopped by an emergency stop (cleared by the next speed)
  bool by_consist;                 // the last speed came from the consist address
  uint32_t fmap;                   // F0-F28
  uint32_t packets, for_us;
  uint8_t cv[LD_NCV];
  // momentum and output
  int32_t cur;                     // current speed, milli-steps, signed (+ = commanded forward)
  int out;                         // motor output, per-mille, signed (+ = motor forward)
  // service mode
  bool sm_ready;                   // the last packet was a reset or a service packet
  dcc_packet_t sm_last;
  uint8_t sm_count;                // identical service packets in a row
  uint32_t sm_packets, sm_acks;
  // operations mode
  dcc_packet_t pom_last;
  uint8_t pom_count;
  uint32_t pom_writes;
} loco_decoder_t;

#define LD_SPEED     1             // speed, direction or e-stop changed
#define LD_FUNCTIONS 2             // a function changed
#define LD_ACK       4             // service mode: acknowledge (pulse the ACK line)
#define LD_CVS       8             // a CV was written (service or ops mode): save the CVs

void loco_decoder_init(loco_decoder_t *d, uint16_t address);
// Returns LD_* flags for what changed (0 if nothing, or not for us).
int loco_decoder_packet(loco_decoder_t *d, const dcc_packet_t *p);
// Advance momentum by ms milliseconds; returns the motor output, per-mille, signed.
int loco_decoder_tick(loco_decoder_t *d, uint32_t ms);
// The output for a speed step (0-126) through the speed curve, per-mille, unsigned.
int loco_decoder_curve(const loco_decoder_t *d, int step);

// CV access (-1 = not a CV this decoder has). Writes follow the rules above; setting CV1/17/18/29
// changes the active address. Returns false if refused.
int loco_decoder_cv(const loco_decoder_t *d, uint16_t cv);
bool loco_decoder_set_cv(loco_decoder_t *d, uint16_t cv, uint8_t value);
bool loco_decoder_has_cv(uint16_t cv);
// After loading saved CVs straight into d->cv: work out the active address again.
void loco_decoder_apply(loco_decoder_t *d);
