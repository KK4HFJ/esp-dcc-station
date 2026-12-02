// store.h: turnouts, states and roster in NVS (see store.c).
#pragma once
void store_load(void);    // at boot, after station_init
void store_start(void);   // the save task
