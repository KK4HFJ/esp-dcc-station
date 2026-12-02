// scheduler.h: decides which packet goes on the track next. Plain C (tested on a PC).
//
// New commands go out first, a few times over; otherwise every loco in the table gets its
// speed refreshed in turn, alternating with its function groups; with nothing to say, idle
// packets. scheduler_next() is the dcc_stream packet source, so it runs in the RMT
// interrupt: everything that touches the tables takes the lock set with scheduler_set_lock().
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "dcc_packet.h"

#define SCHED_MAX_LOCOS 50
#define SCHED_QUEUE     16

typedef struct {
  uint16_t cab;                    // 0 = free slot
  uint8_t speed;                   // DCC speed byte: bit 7 forward, 0 stop, 1 e-stop, 2-127 steps
  uint32_t fmap;                   // F0-F28
  uint8_t fn_cursor;               // which function group the next refresh sends
  bool speed_next;                 // refresh: speed, then a function group, then speed...
} sched_loco_t;

typedef struct {
  dcc_packet_t pkt;
  uint8_t repeats;
  bool burst;                      // repeats go out back to back (POM), not interleaved
} sched_item_t;

typedef struct {
  sched_loco_t locos[SCHED_MAX_LOCOS];
  int refresh;                     // next loco slot to refresh
  sched_item_t queue[SCHED_QUEUE];
  uint8_t qhead, qtail;
  uint32_t sent, sent_queued, sent_refresh, sent_idle;
} scheduler_t;

void scheduler_init(scheduler_t *s);
void scheduler_set_lock(void (*lock)(void), void (*unlock)(void));

// Loco table. speed_byte as dcc_speed_byte(). Return false if the table is full.
bool sched_set_speed(scheduler_t *s, uint16_t cab, uint8_t speed_byte);
bool sched_set_function(scheduler_t *s, uint16_t cab, int fn, bool on);
bool sched_get(scheduler_t *s, uint16_t cab, uint8_t *speed_byte, uint32_t *fmap);
void sched_forget(scheduler_t *s, uint16_t cab);   // cab 0 = forget all
void sched_estop_all(scheduler_t *s);              // every loco to e-stop, plus broadcast e-stops

// Anything else (turnouts): send this packet `repeats` times, ahead of the refresh.
bool sched_queue(scheduler_t *s, const dcc_packet_t *p, uint8_t repeats);
// The same, but all the copies go out back to back, with nothing in between: ops-mode (POM)
// packets, which a decoder acts on only when two identical ones arrive in a row.
bool sched_queue_burst(scheduler_t *s, const dcc_packet_t *p, uint8_t repeats);

// The dcc_stream packet source.
bool scheduler_next(void *ctx, dcc_packet_t *out, uint8_t *preamble);
