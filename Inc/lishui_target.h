#pragma once
#include "config.h"
// Keep the board-specific DMA, ADC ISR and control loop together.
#if defined(DISPLAY_TYPE_IONRISE) && DISPLAY_TYPE == DISPLAY_TYPE_IONRISE && !defined(SENSORLESS) && !defined(NO_HYBRID)
#define ION_HALL_BOARD 1
#define ION_HALL_VERSION 0x0108u
#define HALL_DPWMMIN 1
#endif

// Optional diagnostics and the startup melody. IONRISE Hall defaults them off to leave flash
// headroom on the 32 KB STM32F103C6. Define any of these to 1 in Inc/config.h to restore it.
// The open-phase test stays on when the melody is off: it uses the same tone generator, without the notes.
#ifndef ION_DIAG_POLL
#ifdef ION_HALL_BOARD
#define ION_DIAG_POLL 0
#else
#define ION_DIAG_POLL 1
#endif
#endif
#ifndef ION_SCOPE
#ifdef ION_HALL_BOARD
#define ION_SCOPE 0
#else
#define ION_SCOPE 1
#endif
#endif
#ifndef ION_STARTUP_MELODY
#ifdef ION_HALL_BOARD
#define ION_STARTUP_MELODY 0
#else
#define ION_STARTUP_MELODY 1
#endif
#endif
