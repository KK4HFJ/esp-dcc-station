// board.h: pins and RMT memory per chip. Jumper LOOPBACK_IN_GPIO to DCC_MAIN_GPIO for the
// self-test.
//
// Track outputs A and B (phase 4): one Pololu DRV8874 carrier each, in PH/EN mode (tie its
// PMODE pin to GND). PH and EN are the inputs, CS the current output (to an ADC1 pin), FLT the
// fault output (open drain). One SLEEP pin for both drivers. Driver VIN = the track supply,
// driver GND = ESP32 GND.
#pragma once
#include "sdkconfig.h"

#if CONFIG_IDF_TARGET_ESP32S3
#define DCC_MAIN_GPIO       10
#define LOOPBACK_IN_GPIO    11
#define TX_MEM_SYMBOLS      96     // S3: 48 symbols per block, borrow a second
#define RX_MEM_SYMBOLS      96
#define TRACK_A_PH_GPIO     4
#define TRACK_A_EN_GPIO     5
#define TRACK_A_CS_GPIO     1      // ADC1 channel 0
#define TRACK_A_FLT_GPIO    6
#define TRACK_B_PH_GPIO     7
#define TRACK_B_EN_GPIO     15
#define TRACK_B_CS_GPIO     2      // ADC1 channel 1
#define TRACK_B_FLT_GPIO    16
#define TRACK_SLEEP_GPIO    17
#elif CONFIG_IDF_TARGET_ESP32
#define DCC_MAIN_GPIO       18
#define LOOPBACK_IN_GPIO    19
#define TX_MEM_SYMBOLS      128    // classic: 64 per block, 512 shared by all channels
#define RX_MEM_SYMBOLS      256    // no ping-pong receive: bigger snapshots
#define TRACK_A_PH_GPIO     25
#define TRACK_A_EN_GPIO     26
#define TRACK_A_CS_GPIO     36     // ADC1 channel 0 (VP)
#define TRACK_A_FLT_GPIO    34     // input only, no internal pull-up: add 10 k to 3.3 V
#define TRACK_B_PH_GPIO     32
#define TRACK_B_EN_GPIO     33
#define TRACK_B_CS_GPIO     39     // ADC1 channel 3 (VN)
#define TRACK_B_FLT_GPIO    35     // input only, no internal pull-up: add 10 k to 3.3 V
#define TRACK_SLEEP_GPIO    23
#else
#error "Set the pins for this chip in board.h"
#endif
