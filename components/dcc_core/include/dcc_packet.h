// dcc_packet.h: building NMRA DCC packets (S-9.2, S-9.2.1, S-9.2.3). Pure C, no
// hardware, so it's tested on a PC (test/host) and used on the ESP32.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define DCC_MAX_BYTES 6            // including the error-detection (XOR) byte

typedef struct {
  uint8_t len;                     // bytes in b[], including the XOR byte
  uint8_t b[DCC_MAX_BYTES];
} dcc_packet_t;

// Speed byte for 128-step packets, the same values DCC-EX uses:
// 0 = stop, 1 = emergency stop, 2..127 = speed steps 1..126; bit 7 set = forward.
uint8_t dcc_speed_byte(int step, bool forward, bool estop);

// Locomotive packets. addr 1-127 is a short address, 128-10239 a long one, 0 = broadcast.
bool dcc_speed128(dcc_packet_t *p, uint16_t addr, uint8_t speed_byte);
// group 0: F0-F4, 1: F5-F8, 2: F9-F12, 3: F13-F20, 4: F21-F28; fmap bit n = Fn
bool dcc_functions(dcc_packet_t *p, uint16_t addr, int group, uint32_t fmap);
int dcc_function_group(int fn);                 // which group carries Fn (-1 if none)

void dcc_idle(dcc_packet_t *p);                 // FF 00 FF
void dcc_reset(dcc_packet_t *p);                // 00 00 00
void dcc_estop_all(dcc_packet_t *p);            // broadcast emergency stop

// Basic accessory decoder packet (turnouts). board 0-511, port 0-3, output 0/1
// (0 = closed/diverging off, 1 = thrown), activate = coil on.
bool dcc_accessory(dcc_packet_t *p, uint16_t board, uint8_t port, uint8_t output, bool activate);
// The other way: true if p is a basic accessory packet, with its fields. The linear address
// DCC-EX and JMRI show is (board - 1) * 4 + port + 1.
bool dcc_accessory_parse(const dcc_packet_t *p, uint16_t *board, uint8_t *port, uint8_t *output, bool *activate);

// Service mode (programming track), direct mode. cv is 1-1024.
bool dcc_sm_write_byte(dcc_packet_t *p, uint16_t cv, uint8_t value);
bool dcc_sm_verify_byte(dcc_packet_t *p, uint16_t cv, uint8_t value);
bool dcc_sm_bit(dcc_packet_t *p, uint16_t cv, uint8_t bit, uint8_t value, bool write);

// Operations mode ("POM", programming on the main), long form, to one loco: write a CV, or one bit
// of it. A decoder acts on the second identical copy; there's no answer without RailCom.
bool dcc_pom_write_byte(dcc_packet_t *p, uint16_t addr, uint16_t cv, uint8_t value);
bool dcc_pom_write_bit(dcc_packet_t *p, uint16_t addr, uint16_t cv, uint8_t bit, uint8_t value);

// XOR of every byte; a valid packet (with its XOR byte) gives 0.
uint8_t dcc_xor(const uint8_t *b, int n);
bool dcc_packet_equal(const dcc_packet_t *a, const dcc_packet_t *b);
