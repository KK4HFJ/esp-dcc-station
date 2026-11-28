// board.h: pins and RMT memory per chip. Jumper LOOPBACK_IN_GPIO to DCC_MAIN_GPIO for the
// self-test. Later the MAIN pin goes to the H-bridge input.
#pragma once
#include "sdkconfig.h"

#if CONFIG_IDF_TARGET_ESP32S3
#define DCC_MAIN_GPIO       10
#define LOOPBACK_IN_GPIO    11
#define TX_MEM_SYMBOLS      96     // S3: 48 symbols per block, borrow a second
#define RX_MEM_SYMBOLS      96
#elif CONFIG_IDF_TARGET_ESP32
#define DCC_MAIN_GPIO       18
#define LOOPBACK_IN_GPIO    19
#define TX_MEM_SYMBOLS      128    // classic: 64 per block, 512 shared by all channels
#define RX_MEM_SYMBOLS      256    // no ping-pong receive: bigger snapshots
#else
#error "Set the pins for this chip in board.h"
#endif
