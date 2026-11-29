// tracks_hw.h: the track outputs' pins (see tracks_hw.c and board.h).
#pragma once

void tracks_hw_load(void);        // limits from menuconfig, modes from NVS (or menuconfig); all off
void tracks_hw_start(void);       // after dcc_rmt_start(): pins, ADC, PWM, the 1 ms task
void tracks_hw_save(void);        // the modes, to NVS (after <= ...)
void tracks_hw_diag(int client);  // <D TRACKS>
