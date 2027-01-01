#pragma once
#include <stdint.h>
// TIM1 PWM1, centre aligned. Sample the two smaller duties.
// Never trade the ADC window for modulation. Return actual voltage scale (Q15).
static inline unsigned hall_dpwm(uint16_t s[3]) {
    unsigned a=s[0], b=s[1], c=s[2];
    unsigned lo=a<b?a:b, hi=a>b?a:b;
    if (c<lo) lo=c;
    if (c>hi) hi=c;
    if (hi==lo) return 32768;
    unsigned mid=a+b+c-hi-lo-lo;
    hi-=lo;
    unsigned q=32768, cap=_T*95u/100u;
    if (hi>cap) q=cap*32768u/hi;
    unsigned window=TRIGGER_DEFAULT-ADC_DUR;
    if (mid*q>window*32768u) q=window*32768u/mid;
    for (unsigned k=0;k<3;k++) s[k]=((s[k]-lo)*q)>>15;
    return q;
}
