// prog.h: the programming track (service mode, NMRA S-9.2.3, direct mode). Plain C, tested on
// a PC (test/host/test_prog.c).
//
// Three sides share one prog_t:
//   prog_next()    the PROG dcc_stream's packet source, in the RMT interrupt: sends the steps'
//                  packets, resets between steps, idles when nothing is running
//   prog_sample()  every ~1 ms (the tracks task): the PROG output's current and the bench ACK
//                  pin; spots a decoder acknowledgement during a step's ACK window
//   prog_poll()    every ~1 ms with the station locked: when a step has finished, takes its ACK
//                  (yes or no) and starts the next one, until the operation has its answer
// Everything that touches the shared state takes the lock set with prog_set_lock().
//
// A step ("primitive"):
//   verify byte / bit:  reset x3, verify x5, reset x1   (ACK window: the verify packets and the reset)
//   write byte / bit:   reset x3, write x5, reset x6    (window over the writes and the recovery resets)
//   power-up:           reset x20 first, when the output has just been switched on
// then PROG_GRACE_MS of resets, so the last packets have really left the RMT buffer and an ACK still
// being measured is counted.
//
// ACK: the current at least ack_ma above the baseline (a slow average taken outside the windows),
// or the ACK pin high, for at least PROG_ACK_MIN_SAMPLES samples in a row (about 3 ms; a decoder
// sends 6 ms, S-9.2.3).
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "dcc_packet.h"

#define PROG_GRACE_MS          20
#define PROG_STEP_TIMEOUT_MS 1000
#define PROG_ACK_MIN_SAMPLES    3
#define PROG_READ_TRIES         2     // a read whose final byte verify fails is tried once more
#define PROG_WRITE_TRIES        2
#define PROG_POWERUP_RESETS    20

typedef enum {
  PROG_NONE,
  PROG_READ_CV,          // <R cv>: 8 bit verifies, then a byte verify
  PROG_VERIFY_CV,        // <V cv value>: verify the guess; if wrong, read it
  PROG_VERIFY_BIT,       // <V cv bit value>: verify the guess, then the other value
  PROG_WRITE_CV,         // <W cv value>: write, then verify
  PROG_WRITE_BIT,        // <B cv bit value>: write the bit, then verify it
  PROG_READ_ADDR,        // <R>: CV29, then CV17+18 (long) or CV1 (short)
  PROG_WRITE_ADDR,       // <W addr>: CV1 + CV29 bit 5 clear, or CV17, CV18 + CV29 bit 5 set
} prog_op_t;

typedef enum { PROG_IDLE, PROG_BUSY, PROG_DONE } prog_status_t;

typedef struct {
  dcc_packet_t pkt;
  uint8_t left;
  bool window;
} prog_seg_t;

typedef struct {
  uint16_t cv;
  int8_t bit;                     // -1 = whole byte
  uint8_t value;
} prog_write_t;

typedef struct {
  // ---- the operation (task side) ----
  prog_op_t op;
  uint16_t cv;
  uint8_t bit, value;
  prog_op_t done_op;              // when done: which operation it was (op is PROG_NONE again)
  int result;                     // when done: the answer, or -1
  int pc;                         // where the operation is
  bool warming;                   // the power-up resets are going out
  prog_write_t writes[3];
  uint8_t nwrites, wtries;
  uint16_t rd_cv;                 // the byte being read
  int8_t rd_bit;
  uint8_t rd_val, rd_tries;
  int v17;                        // <R>: CV17, while CV18 is read
  uint32_t step_start, done_at;
  bool done_seen;
  bool finished;                  // result ready for the next prog_poll

  // ---- the step in flight (shared with the interrupt) ----
  prog_seg_t seg[3];
  uint8_t nseg, iseg;
  volatile bool seg_done;         // the interrupt has handed over the step's last packet
  volatile bool window;           // an ACK counts now

  // ---- ACK detection (prog_sample) ----
  int ack_ma;                     // 0 = don't use the current, only the pin
  int base_x16;                   // baseline current x16
  uint8_t run;                    // samples in a row over the line
  volatile bool acked;            // this step was acknowledged

  // ---- statistics (<D PROG>) ----
  uint32_t packets, steps, acks;
  int last_run_ms, last_peak_ma;  // the last operation's longest ACK (samples ~ ms) and highest current over the baseline
  int peak;                       // working: this step's
} prog_t;

void prog_init(prog_t *p, int ack_ma);
void prog_set_lock(void (*lock)(void), void (*unlock)(void));

// Start an operation. cv 1-1024, bit 0-7, value 0-255 (bit value 0/1), addr 1-10239 for WRITE_ADDR
// (passed in cv). fresh_power: the output has just been switched on, so 20 resets go first.
// Returns false if one is already running or the arguments are out of range.
bool prog_start(prog_t *p, prog_op_t op, uint16_t cv, uint8_t bit, uint8_t value, bool fresh_power, uint32_t now_ms);
bool prog_busy(const prog_t *p);
// Stop it (the output was switched off or tripped): the result is -1, reported by the next poll.
void prog_abort(prog_t *p);
// PROG_DONE once per operation, with p->result and p->done_op set. PROG_BUSY while it runs.
prog_status_t prog_poll(prog_t *p, uint32_t now_ms);

// The PROG output's latest current in mA (0 if there's no sense) and the ACK pin.
void prog_sample(prog_t *p, int ma, bool ack_pin, uint32_t now_ms);
int prog_baseline(const prog_t *p);

// The dcc_stream packet source for the PROG output.
bool prog_next(void *ctx, dcc_packet_t *out, uint8_t *preamble);
