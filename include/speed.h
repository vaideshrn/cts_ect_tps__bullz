
#ifndef SPEED_H
#define SPEED_H

#include <stdint.h>

/*
 * TIM2 Input Capture Mapping
 * Timer tick: 100 kHz (10 us per tick)
 *
 * PA0 -> TIM2_CH1 -> CFR
 * PA1 -> TIM2_CH2 -> FFR
 * PA2 -> TIM2_CH3 -> RPM
 */

void Speed_Init(void);
void Speed_Reset(void);

/* Frequency getters in millihertz */
uint32_t Speed_GetCh1_mHz(void);
uint32_t Speed_GetCh2_mHz(void);
uint32_t Speed_GetCh3_mHz(void);

/* Total captured pulses */
uint32_t Speed_GetCh1_Pulses(void);
uint32_t Speed_GetCh2_Pulses(void);
uint32_t Speed_GetCh3_Pulses(void);

void Speed_Reset_Pulses(void);

/* Convert frequency in mHz to RPM */
uint32_t Speed_mHzToRPM(uint32_t freq_mhz,
                        uint32_t pulses_per_rev);

#endif
