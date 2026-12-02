// scheduler.c: see scheduler.h.
#include "scheduler.h"
#include <string.h>
#include "dcc_stream.h"

static void nolock(void) {}
static void (*lock_fn)(void) = nolock;
static void (*unlock_fn)(void) = nolock;
#define LOCK() lock_fn()
#define UNLOCK() unlock_fn()

void scheduler_set_lock(void (*lock)(void), void (*unlock)(void)) {
  lock_fn = lock ? lock : nolock;
  unlock_fn = unlock ? unlock : nolock;
}

void scheduler_init(scheduler_t *s) { memset(s, 0, sizeof *s); }

// ---- queue (call with the lock held) --------------------------------------------------
static bool push_item(scheduler_t *s, const dcc_packet_t *p, uint8_t repeats, bool burst) {
  uint8_t next = (uint8_t)((s->qtail + 1) % SCHED_QUEUE);
  if (next == s->qhead) return false;               // full
  s->queue[s->qtail].pkt = *p;
  s->queue[s->qtail].repeats = repeats ? repeats : 1;
  s->queue[s->qtail].burst = burst;
  s->qtail = next;
  return true;
}

static bool push(scheduler_t *s, const dcc_packet_t *p, uint8_t repeats) { return push_item(s, p, repeats, false); }

bool sched_queue_burst(scheduler_t *s, const dcc_packet_t *p, uint8_t repeats) {
  LOCK();
  bool ok = push_item(s, p, repeats, true);
  UNLOCK();
  return ok;
}

bool sched_queue(scheduler_t *s, const dcc_packet_t *p, uint8_t repeats) {
  LOCK();
  bool ok = push(s, p, repeats);
  UNLOCK();
  return ok;
}

// ---- loco table (lock held) -----------------------------------------------------------
static sched_loco_t *find(scheduler_t *s, uint16_t cab, bool create) {
  sched_loco_t *free_slot = NULL;
  for (int i = 0; i < SCHED_MAX_LOCOS; i++) {
    if (s->locos[i].cab == cab) return &s->locos[i];
    if (!s->locos[i].cab && !free_slot) free_slot = &s->locos[i];
  }
  if (!create || !free_slot) return NULL;
  memset(free_slot, 0, sizeof *free_slot);
  free_slot->cab = cab;
  free_slot->speed = 0x80;                          // forward, stopped
  free_slot->speed_next = true;
  return free_slot;
}

bool sched_set_speed(scheduler_t *s, uint16_t cab, uint8_t speed_byte) {
  dcc_packet_t p;
  if (!cab || !dcc_speed128(&p, cab, speed_byte)) return false;
  LOCK();
  sched_loco_t *l = find(s, cab, true);
  if (l) {
    l->speed = speed_byte;
    push(s, &p, 2);                                 // out now, twice; then the refresh keeps it up
  }
  UNLOCK();
  return l != NULL;
}

bool sched_set_function(scheduler_t *s, uint16_t cab, int fn, bool on) {
  int g = dcc_function_group(fn);
  if (!cab || g < 0) return false;
  LOCK();
  sched_loco_t *l = find(s, cab, true);
  if (l) {
    if (on) l->fmap |= 1u << fn; else l->fmap &= ~(1u << fn);
    dcc_packet_t p;
    if (dcc_functions(&p, cab, g, l->fmap)) push(s, &p, 2);
  }
  UNLOCK();
  return l != NULL;
}

bool sched_get(scheduler_t *s, uint16_t cab, uint8_t *speed_byte, uint32_t *fmap) {
  LOCK();
  sched_loco_t *l = find(s, cab, false);
  if (l) { *speed_byte = l->speed; *fmap = l->fmap; }
  UNLOCK();
  return l != NULL;
}

void sched_forget(scheduler_t *s, uint16_t cab) {
  LOCK();
  for (int i = 0; i < SCHED_MAX_LOCOS; i++)
    if (s->locos[i].cab && (cab == 0 || s->locos[i].cab == cab)) s->locos[i].cab = 0;
  UNLOCK();
}

void sched_estop_all(scheduler_t *s) {
  dcc_packet_t p;
  dcc_estop_all(&p);
  LOCK();
  for (int i = 0; i < SCHED_MAX_LOCOS; i++)
    if (s->locos[i].cab) s->locos[i].speed = (uint8_t)((s->locos[i].speed & 0x80) | 1);
  s->qhead = s->qtail;                              // drop anything still waiting: stop comes first
  push(s, &p, 4);
  UNLOCK();
}

// ---- the next packet (RMT interrupt) ---------------------------------------------------
// Which function groups a loco gets refreshed: F0-F4 always, the others once any of their
// functions has been used.
static int next_group(sched_loco_t *l) {
  static const uint32_t mask[5] = {0x1Fu, 0x1E0u, 0x1E00u, 0x1FE000u, 0x1FE00000u};
  for (int k = 0; k < 5; k++) {
    int g = (l->fn_cursor + k) % 5;
    if (g == 0 || (l->fmap & mask[g])) {
      l->fn_cursor = (uint8_t)((g + 1) % 5);
      return g;
    }
  }
  return 0;
}

bool scheduler_next(void *ctx, dcc_packet_t *out, uint8_t *preamble) {
  scheduler_t *s = ctx;
  *preamble = DCC_PREAMBLE_MAIN;
  LOCK();
  s->sent++;
  if (s->qhead != s->qtail) {                       // new commands first
    sched_item_t *it = &s->queue[s->qhead];
    *out = it->pkt;
    if (--it->repeats == 0) s->qhead = (uint8_t)((s->qhead + 1) % SCHED_QUEUE);
    else if (it->burst) { /* stays at the head: the next copy goes out next */ }
    else {                                          // re-queue at the back: no back-to-back repeats
      sched_item_t again = *it;
      s->qhead = (uint8_t)((s->qhead + 1) % SCHED_QUEUE);
      push(s, &again.pkt, again.repeats);
    }
    s->sent_queued++;
    UNLOCK();
    return true;
  }
  for (int k = 0; k < SCHED_MAX_LOCOS; k++) {       // refresh the next loco in the table
    sched_loco_t *l = &s->locos[s->refresh];
    if (l->cab) {
      if (l->speed_next) dcc_speed128(out, l->cab, l->speed);
      else dcc_functions(out, l->cab, next_group(l), l->fmap);
      l->speed_next = !l->speed_next;
      if (l->speed_next) s->refresh = (s->refresh + 1) % SCHED_MAX_LOCOS;
      s->sent_refresh++;
      UNLOCK();
      return true;
    }
    s->refresh = (s->refresh + 1) % SCHED_MAX_LOCOS;
  }
  s->sent_idle++;
  UNLOCK();
  dcc_idle(out);
  return true;
}
