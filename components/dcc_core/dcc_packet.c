// dcc_packet.c: see dcc_packet.h. Written from the NMRA standards S-9.2, S-9.2.1 and S-9.2.3.
#include "dcc_packet.h"
#include <string.h>

uint8_t dcc_xor(const uint8_t *b, int n) {
  uint8_t x = 0;
  for (int i = 0; i < n; i++) x ^= b[i];
  return x;
}

bool dcc_packet_equal(const dcc_packet_t *a, const dcc_packet_t *b) {
  return a->len == b->len && memcmp(a->b, b->b, a->len) == 0;
}

static void finish(dcc_packet_t *p, int n) {
  p->b[n] = dcc_xor(p->b, n);
  p->len = (uint8_t)(n + 1);
}

// Address bytes: short (1 byte) or long (2 bytes, 11AAAAAA AAAAAAAA). Returns count, 0 if invalid.
static int put_addr(uint8_t *b, uint16_t addr) {
  if (addr <= 127) { b[0] = (uint8_t)addr; return 1; }
  if (addr > 10239) return 0;
  b[0] = (uint8_t)(0xC0 | (addr >> 8));
  b[1] = (uint8_t)(addr & 0xFF);
  return 2;
}

uint8_t dcc_speed_byte(int step, bool forward, bool estop) {
  uint8_t v;
  if (estop) v = 1;
  else if (step <= 0) v = 0;
  else v = (uint8_t)((step > 126 ? 126 : step) + 1);
  return (uint8_t)(v | (forward ? 0x80 : 0));
}

bool dcc_speed128(dcc_packet_t *p, uint16_t addr, uint8_t speed_byte) {
  int n = put_addr(p->b, addr);
  if (!n) return false;
  p->b[n++] = 0x3F;                       // 001 11111: advanced operations, 128 speed steps
  p->b[n++] = speed_byte;
  finish(p, n);
  return true;
}

int dcc_function_group(int fn) {
  if (fn < 0) return -1;
  if (fn <= 4) return 0;
  if (fn <= 8) return 1;
  if (fn <= 12) return 2;
  if (fn <= 20) return 3;
  if (fn <= 28) return 4;
  return -1;
}

bool dcc_functions(dcc_packet_t *p, uint16_t addr, int group, uint32_t f) {
  int n = put_addr(p->b, addr);
  if (!n) return false;
  switch (group) {
    case 0:   // 100DDDDD: bit 4 = F0 (headlight), bits 0-3 = F1-F4
      p->b[n++] = (uint8_t)(0x80 | ((f & 1) << 4) | ((f >> 1) & 0x0F));
      break;
    case 1:   // 1011DDDD: F5-F8
      p->b[n++] = (uint8_t)(0xB0 | ((f >> 5) & 0x0F));
      break;
    case 2:   // 1010DDDD: F9-F12
      p->b[n++] = (uint8_t)(0xA0 | ((f >> 9) & 0x0F));
      break;
    case 3:   // 11011110 DDDDDDDD: F13-F20
      p->b[n++] = 0xDE;
      p->b[n++] = (uint8_t)((f >> 13) & 0xFF);
      break;
    case 4:   // 11011111 DDDDDDDD: F21-F28
      p->b[n++] = 0xDF;
      p->b[n++] = (uint8_t)((f >> 21) & 0xFF);
      break;
    default:
      return false;
  }
  finish(p, n);
  return true;
}

void dcc_idle(dcc_packet_t *p) { p->b[0] = 0xFF; p->b[1] = 0x00; finish(p, 2); }
void dcc_reset(dcc_packet_t *p) { p->b[0] = 0x00; p->b[1] = 0x00; finish(p, 2); }
void dcc_estop_all(dcc_packet_t *p) { dcc_speed128(p, 0, 0x01); }

bool dcc_accessory(dcc_packet_t *p, uint16_t board, uint8_t port, uint8_t output, bool activate) {
  if (board > 511 || port > 3 || output > 1) return false;
  // 10AAAAAA 1AAACDDD: low 6 address bits, then the high 3 bits inverted, C = activate,
  // DD = port, D = which output of the pair
  p->b[0] = (uint8_t)(0x80 | (board & 0x3F));
  p->b[1] = (uint8_t)(0x80 | ((~(board >> 6) & 0x07) << 4) | (activate ? 0x08 : 0) | (port << 1) | output);
  finish(p, 2);
  return true;
}

bool dcc_accessory_parse(const dcc_packet_t *p, uint16_t *board, uint8_t *port, uint8_t *output, bool *activate) {
  if (p->len != 3 || (p->b[0] & 0xC0) != 0x80 || !(p->b[1] & 0x80)) return false;
  *board = (uint16_t)((p->b[0] & 0x3F) | ((~(p->b[1] >> 4) & 0x07) << 6));
  *port = (uint8_t)((p->b[1] >> 1) & 3);
  *output = (uint8_t)(p->b[1] & 1);
  *activate = (p->b[1] & 0x08) != 0;
  return true;
}

// Direct mode: 0111CCAA AAAAAAAA DDDDDDDD, CC = 01 verify, 11 write, 10 bit manipulation
static bool sm(dcc_packet_t *p, uint8_t cc, uint16_t cv, uint8_t data) {
  if (cv < 1 || cv > 1024) return false;
  uint16_t a = (uint16_t)(cv - 1);
  p->b[0] = (uint8_t)(0x70 | (cc << 2) | ((a >> 8) & 0x03));
  p->b[1] = (uint8_t)(a & 0xFF);
  p->b[2] = data;
  finish(p, 3);
  return true;
}

bool dcc_sm_write_byte(dcc_packet_t *p, uint16_t cv, uint8_t value) { return sm(p, 3, cv, value); }
bool dcc_sm_verify_byte(dcc_packet_t *p, uint16_t cv, uint8_t value) { return sm(p, 1, cv, value); }

bool dcc_sm_bit(dcc_packet_t *p, uint16_t cv, uint8_t bit, uint8_t value, bool write) {
  if (bit > 7 || value > 1) return false;
  return sm(p, 2, cv, (uint8_t)(0xE0 | (write ? 0x10 : 0) | (value << 3) | bit));   // 111KDBBB
}

// Operations mode (S-9.2.1 long form): address, 1110CCVV, VVVVVVVV, DDDDDDDD
static bool pom(dcc_packet_t *p, uint16_t addr, uint8_t cc, uint16_t cv, uint8_t data) {
  if (addr == 0 || cv < 1 || cv > 1024) return false;
  int n = put_addr(p->b, addr);
  if (!n) return false;
  uint16_t a = (uint16_t)(cv - 1);
  p->b[n] = (uint8_t)(0xE0 | (cc << 2) | (a >> 8));
  p->b[n + 1] = (uint8_t)(a & 0xFF);
  p->b[n + 2] = data;
  finish(p, n + 3);
  return true;
}

bool dcc_pom_write_byte(dcc_packet_t *p, uint16_t addr, uint16_t cv, uint8_t value) { return pom(p, addr, 3, cv, value); }

bool dcc_pom_write_bit(dcc_packet_t *p, uint16_t addr, uint16_t cv, uint8_t bit, uint8_t value) {
  if (bit > 7 || value > 1) return false;
  return pom(p, addr, 2, cv, (uint8_t)(0xF0 | (value << 3) | bit));                // 1111DBBB: write
}
