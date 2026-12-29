#pragma once
#include "config.h"
// Keep the board-specific DMA, ADC ISR and control loop together.
#if defined(DISPLAY_TYPE_IONRISE) && DISPLAY_TYPE == DISPLAY_TYPE_IONRISE && !defined(SENSORLESS) && !defined(NO_HYBRID)
#define ION_HALL_BOARD 1
#define ION_HALL_VERSION 0x0104u
#endif
