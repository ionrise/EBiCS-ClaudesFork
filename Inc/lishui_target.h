#pragma once
#include "config.h"
// Keep the board-specific DMA, ADC ISR and control loop together.
// Hall 1.9 runs with the IONRISE display and with a Kunteng LCD3 / LCD5 / LCD8.
#if defined(DISPLAY_TYPE_KUNTENG) && (DISPLAY_TYPE == DISPLAY_TYPE_IONRISE || DISPLAY_TYPE == DISPLAY_TYPE_KUNTENG) && !defined(SENSORLESS) && !defined(NO_HYBRID)
#define ION_HALL_BOARD 1
#define ION_HALL_VERSION 0x0109u
#define HALL_DPWMMIN 1

// Board limits in ADC counts, 38 mA per count. Zero sits near 1012/1041/1063 counts and current
// INTO the motor lowers the reading, so this direction runs out of range at about 36 A.
#define ION_PHASE_MAX 1316        // 50.0 A, highest phase current setting
#define ION_PHASE_HIGH_DUTY 789   // 30.0 A, vector cap once the highest duty phase cannot be sampled
#define ION_TRIP_MAX 1973         // 75.0 A, highest trip setting
#define ION_ADC_LOW 64            // the amplifier output may stop above the ADC rail: 52 mV reserve
#define ION_ADC_HIGH 4078
#define ION_SUM_MAX 160           // 6.1 A, phase current sum of a valid three phase reading
#define ION_THREE_DUTY 1700       // all three low sides conduct long enough up to this compare value
#define ION_U_FULL 1400           // voltage demand: full phase current below, ION_PHASE_HIGH_DUTY ...
#define ION_U_HIGH 1700           // ... above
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
