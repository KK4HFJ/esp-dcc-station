// prog.c: see prog.h. Written from NMRA S-9.2.3 (service mode, direct mode).
#include "prog.h"
#include <string.h>
#include "dcc_stream.h"

static void nolock(void) {}
static void (*lock_fn)(void) = nolock;
static void (*unlock_fn)(void) = nolock;
#define LOCK() lock_fn()
#define UNLOCK() unlock_fn()

void prog_set_lock(void (*lock)(void), void (*unlock)(void)) {
  lock_fn = lock ? lock : nolock;
  unlock_fn = unlock ? unlock : nolock;
}

void prog_init(prog_t *p, int ack_ma) {
  memset(p, 0, sizeof *p);
  p->ack_ma = ack_ma;
}

bool prog_busy(const prog_t *p) { return p->op != PROG_NONE; }

int prog_baseline(const prog_t *p) { return p->base_x16 / 16; }

// ---- steps (lock held) ----------------------------------------------------------------------
static void seg(prog_t *p, const dcc_packet_t *pkt, uint8_t n, bool window) {
  prog_seg_t *s = &p->seg[p->nseg++];
  s->pkt = *pkt;
  s->left = n;
  s->window = window;
}

static void begin_step(prog_t *p) {
  p->nseg = p->iseg = 0;
  p->seg_done = false;
  p->window = false;
  p->acked = false;
  p->run = 0;
  p->peak = 0;
  p->done_seen = false;
  p->steps++;
}

static void step_powerup(prog_t *p) {
  dcc_packet_t r;
  dcc_reset(&r);
  begin_step(p);
  seg(p, &r, PROG_POWERUP_RESETS, false);
}

// verify: reset x3, packet x5, reset x1; write: reset x3, packet x5, reset x6
static void step_packet(prog_t *p, const dcc_packet_t *pkt, bool write) {
  dcc_packet_t r;
  dcc_reset(&r);
  begin_step(p);
  seg(p, &r, 3, false);
  seg(p, pkt, 5, true);
  seg(p, &r, write ? 6 : 1, true);
}

static void verify_byte(prog_t *p, uint16_t cv, uint8_t v) {
  dcc_packet_t k; dcc_sm_verify_byte(&k, cv, v); step_packet(p, &k, false);
}
static void verify_bit(prog_t *p, uint16_t cv, uint8_t bit, uint8_t v) {
  dcc_packet_t k; dcc_sm_bit(&k, cv, bit, v, false); step_packet(p, &k, false);
}
static void write_byte(prog_t *p, uint16_t cv, uint8_t v) {
  dcc_packet_t k; dcc_sm_write_byte(&k, cv, v); step_packet(p, &k, true);
}
static void write_bit(prog_t *p, uint16_t cv, uint8_t bit, uint8_t v) {
  dcc_packet_t k; dcc_sm_bit(&k, cv, bit, v, true); step_packet(p, &k, true);
}

static void finish(prog_t *p, int result) {
  p->result = result;
  p->finished = true;
  p->nseg = p->iseg = 0;                 // the interrupt goes back to idles
  p->window = false;
}

// ---- reading a byte: 8 bit verifies ("is bit n a 1?"), then the whole byte to confirm ----------
#define READING (-2)

static void read_begin(prog_t *p, uint16_t cv) {
  p->rd_cv = cv;
  p->rd_bit = 0;
  p->rd_val = 0;
  p->rd_tries = 0;
  verify_bit(p, cv, 0, 1);
}

// After each step of a read: READING while it goes on, else the value or -1.
static int read_next(prog_t *p, bool ack) {
  if (p->rd_bit < 8) {
    if (ack) p->rd_val |= (uint8_t)(1u << p->rd_bit);
    if (++p->rd_bit < 8) verify_bit(p, p->rd_cv, (uint8_t)p->rd_bit, 1);
    else verify_byte(p, p->rd_cv, p->rd_val);
    return READING;
  }
  if (ack) return p->rd_val;
  if (++p->rd_tries < PROG_READ_TRIES) {
    p->rd_bit = 0;
    p->rd_val = 0;
    verify_bit(p, p->rd_cv, 0, 1);
    return READING;
  }
  return -1;
}

// ---- writing: each item written, then verified (pc = 2 * item + 0 write / 1 verify) ---------
static void write_item(prog_t *p, bool verify) {
  const prog_write_t *w = &p->writes[p->pc / 2];
  if (w->bit < 0) { if (verify) verify_byte(p, w->cv, w->value); else write_byte(p, w->cv, w->value); }
  else if (verify) verify_bit(p, w->cv, (uint8_t)w->bit, w->value);
  else write_bit(p, w->cv, (uint8_t)w->bit, w->value);
}

// Returns true when the operation is over (finish() called).
static bool write_next(prog_t *p, bool ack, int success_result) {
  if (p->pc % 2 == 0) { p->pc++; write_item(p, true); return false; }   // written: verify it
  if (!ack) {                                                             // verify failed
    if (++p->wtries < PROG_WRITE_TRIES) { p->pc--; write_item(p, false); return false; }
    finish(p, -1);
    return true;
  }
  p->wtries = 0;
  p->pc++;
  if (p->pc / 2 >= p->nwrites) { finish(p, success_result); return true; }
  write_item(p, false);
  return false;
}

// ---- the operations ---------------------------------------------------------------------------
static void op_begin(prog_t *p) {
  p->pc = 0;
  switch (p->op) {
    case PROG_READ_CV:    read_begin(p, p->cv); break;
    case PROG_VERIFY_CV:  verify_byte(p, p->cv, p->value); break;
    case PROG_VERIFY_BIT: verify_bit(p, p->cv, p->bit, p->value); break;
    case PROG_READ_ADDR:  read_begin(p, 29); break;
    case PROG_WRITE_CV:
    case PROG_WRITE_BIT:
    case PROG_WRITE_ADDR: write_item(p, false); break;
    default: finish(p, -1);
  }
}

static void advance(prog_t *p, bool ack) {
  int v;
  if (p->warming) { p->warming = false; op_begin(p); return; }
  switch (p->op) {
    case PROG_READ_CV:
      if ((v = read_next(p, ack)) != READING) finish(p, v);
      return;
    case PROG_VERIFY_CV:
      if (p->pc == 0) {
        if (ack) { finish(p, p->value); return; }
        p->pc = 1;
        read_begin(p, p->cv);                  // the guess was wrong: read the real value
        return;
      }
      if ((v = read_next(p, ack)) != READING) finish(p, v);
      return;
    case PROG_VERIFY_BIT:
      if (p->pc == 0) {
        if (ack) { finish(p, p->value); return; }
        p->pc = 1;
        verify_bit(p, p->cv, p->bit, (uint8_t)!p->value);
        return;
      }
      finish(p, ack ? !p->value : -1);
      return;
    case PROG_WRITE_CV:
    case PROG_WRITE_BIT:
      write_next(p, ack, p->value);
      return;
    case PROG_WRITE_ADDR:
      write_next(p, ack, p->cv);
      return;
    case PROG_READ_ADDR:
      if ((v = read_next(p, ack)) == READING) return;
      if (v < 0) { finish(p, -1); return; }
      switch (p->pc) {
        case 0:                                // CV29: bit 5 set = long address
          p->pc = (v & 0x20) ? 1 : 3;
          read_begin(p, (v & 0x20) ? 17 : 1);
          return;
        case 1:
          p->v17 = v;
          p->pc = 2;
          read_begin(p, 18);
          return;
        case 2:
          finish(p, ((p->v17 & 0x3F) << 8) | v);
          return;
        default:
          finish(p, v & 0x7F);
          return;
      }
    default:
      finish(p, -1);
  }
}

bool prog_start(prog_t *p, prog_op_t op, uint16_t cv, uint8_t bit, uint8_t value, bool fresh_power, uint32_t now_ms) {
  bool ok = true;
  switch (op) {
    case PROG_READ_ADDR: break;
    case PROG_WRITE_ADDR: ok = cv >= 1 && cv <= 10239; break;
    case PROG_VERIFY_BIT: case PROG_WRITE_BIT: ok = cv >= 1 && cv <= 1024 && bit <= 7 && value <= 1; break;
    case PROG_READ_CV: case PROG_VERIFY_CV: case PROG_WRITE_CV: ok = cv >= 1 && cv <= 1024; break;
    default: ok = false;
  }
  if (!ok) return false;
  LOCK();
  if (p->op != PROG_NONE) { UNLOCK(); return false; }
  p->op = op;
  p->cv = cv;
  p->bit = bit;
  p->value = value;
  p->result = -1;
  p->finished = false;
  p->wtries = 0;
  p->nwrites = 0;
  p->last_run_ms = p->last_peak_ma = 0;
  if (op == PROG_WRITE_CV) p->writes[p->nwrites++] = (prog_write_t){cv, -1, value};
  if (op == PROG_WRITE_BIT) p->writes[p->nwrites++] = (prog_write_t){cv, (int8_t)bit, value};
  if (op == PROG_WRITE_ADDR) {
    if (cv <= 127) {
      p->writes[p->nwrites++] = (prog_write_t){1, -1, (uint8_t)cv};
      p->writes[p->nwrites++] = (prog_write_t){29, 5, 0};
    } else {
      p->writes[p->nwrites++] = (prog_write_t){17, -1, (uint8_t)(0xC0 | (cv >> 8))};
      p->writes[p->nwrites++] = (prog_write_t){18, -1, (uint8_t)(cv & 0xFF)};
      p->writes[p->nwrites++] = (prog_write_t){29, 5, 1};
    }
  }
  p->step_start = now_ms;
  if (fresh_power) { p->warming = true; step_powerup(p); }
  else { p->warming = false; op_begin(p); }
  UNLOCK();
  return true;
}

void prog_abort(prog_t *p) {
  LOCK();
  if (p->op != PROG_NONE && !p->finished) finish(p, -1);
  UNLOCK();
}

prog_status_t prog_poll(prog_t *p, uint32_t now_ms) {
  LOCK();
  if (p->op == PROG_NONE) { UNLOCK(); return PROG_IDLE; }
  if (!p->finished) {
    if (!p->seg_done) {
      if (now_ms - p->step_start > PROG_STEP_TIMEOUT_MS) finish(p, -1);   // the signal isn't going out
    } else {
      if (!p->done_seen) { p->done_seen = true; p->done_at = now_ms; }
      if (now_ms - p->done_at >= PROG_GRACE_MS) {
        bool ack = p->acked;
        if (ack) p->acks++;
        if (p->peak > p->last_peak_ma) p->last_peak_ma = p->peak;
        p->window = false;
        advance(p, ack);
        p->step_start = now_ms;
      }
    }
  }
  if (p->finished) {
    p->done_op = p->op;
    p->op = PROG_NONE;
    p->finished = false;
    UNLOCK();
    return PROG_DONE;
  }
  UNLOCK();
  return PROG_BUSY;
}

void prog_sample(prog_t *p, int ma, bool ack_pin, uint32_t now_ms) {
  (void)now_ms;
  LOCK();
  int base = p->base_x16 / 16;
  if (p->window) {
    int over = ma - base;
    if (over > p->peak) p->peak = over;
    bool raw = ack_pin || (p->ack_ma > 0 && over >= p->ack_ma);
    if (raw) {
      if (p->run < 255) p->run++;
      if (p->run > p->last_run_ms) p->last_run_ms = p->run;
      if (p->run >= PROG_ACK_MIN_SAMPLES) p->acked = true;
    } else p->run = 0;
  } else {
    p->base_x16 += ma - base;              // about a 16 ms average, kept outside the windows only
    p->run = 0;
  }
  UNLOCK();
}

// ---- the packet source (RMT interrupt) -----------------------------------------------------
bool prog_next(void *ctx, dcc_packet_t *out, uint8_t *preamble) {
  prog_t *p = ctx;
  *preamble = DCC_PREAMBLE_PROG;
  LOCK();
  p->packets++;
  if (p->iseg < p->nseg) {
    prog_seg_t *s = &p->seg[p->iseg];
    *out = s->pkt;
    if (s->window) p->window = true;
    if (--s->left == 0 && ++p->iseg == p->nseg) p->seg_done = true;
  } else if (p->op != PROG_NONE && !p->finished) {
    dcc_reset(out);                        // between steps: decoders stay in service mode
  } else {
    dcc_idle(out);
  }
  UNLOCK();
  return true;
}
