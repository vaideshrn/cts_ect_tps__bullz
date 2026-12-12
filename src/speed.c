
#include "speed.h"
#include "ch32fun.h"
#include <stdint.h>

#ifndef FUNCONF_SYSTEM_CORE_CLOCK
#define FUNCONF_SYSTEM_CORE_CLOCK 72000000U
#endif

/* Target 100 kHz timer tick (10 us per tick) */
#define SPEED_TICK_HZ           100000UL
#define SPEED_MHZ_SCALE         100000000UL
#define SPEED_TIMER_MAX_COUNT   65536UL
#define SPEED_TIMEOUT_OVERFLOWS 2UL

/* Channel 1 (PA0 / TIM2_CH1) state */
static volatile uint32_t ch1_prev_capture = 0;
static volatile uint32_t ch1_overflows = 0;
static volatile uint32_t ch1_freq_mhz = 0;
static volatile uint32_t ch1_pulses = 0;
static volatile uint8_t ch1_first_edge = 1;

/* Channel 2 (PA1 / TIM2_CH2) state */
static volatile uint32_t ch2_prev_capture = 0;
static volatile uint32_t ch2_overflows = 0;
static volatile uint32_t ch2_freq_mhz = 0;
static volatile uint32_t ch2_pulses = 0;
static volatile uint8_t ch2_first_edge = 1;

/* Channel 3 (PA2 / TIM2_CH3) state - RPM */
static volatile uint32_t ch3_prev_capture = 0;
static volatile uint32_t ch3_overflows = 0;
static volatile uint32_t ch3_freq_mhz = 0;
static volatile uint32_t ch3_pulses = 0;
static volatile uint8_t ch3_first_edge = 1;


/* Calculate elapsed timer ticks, accounting for overflows */
static uint32_t Compute_Elapsed_Ticks(uint32_t curr,
                                      uint32_t prev,
                                      uint32_t overflows)
{
    if (curr >= prev)
    {
        return (overflows * SPEED_TIMER_MAX_COUNT) + (curr - prev);
    }
    else
    {
        if (overflows == 0)
        {
            return 0;
        }

        return ((overflows - 1UL) * SPEED_TIMER_MAX_COUNT) +
               (SPEED_TIMER_MAX_COUNT - prev) + curr;
    }
}


/* TIM2 interrupt handler */
void TIM2_IRQHandler(void) __attribute__((interrupt));

void TIM2_IRQHandler(void)
{
    uint16_t status = TIM2->INTFR;
    uint16_t clear_mask = 0xFFFFU;

    /* 1. Channel 1 Capture (PA0 / TIM2_CH1) */
    if (status & (1U << 1))
    {
        uint32_t curr = TIM2->CH1CVR & 0xFFFFUL;
        uint32_t ovf = ch1_overflows;

        if ((status & (1U << 0)) &&
            (ovf > 0) &&
            (curr < ch1_prev_capture))
        {
            ovf--;
        }

        ch1_pulses++;

        if (ch1_first_edge)
        {
            ch1_prev_capture = curr;
            ch1_first_edge = 0;
        }
        else
        {
            uint32_t ticks = Compute_Elapsed_Ticks(
                curr, ch1_prev_capture, ovf);

            if (ticks > 0)
            {
                ch1_freq_mhz = SPEED_MHZ_SCALE / ticks;
            }

            ch1_prev_capture = curr;
        }

        ch1_overflows = 0;
        clear_mask &= ~(1U << 1);
    }


    /* 2. Channel 2 Capture (PA1 / TIM2_CH2) */
    if (status & (1U << 2))
    {
        uint32_t curr = TIM2->CH2CVR & 0xFFFFUL;
        uint32_t ovf = ch2_overflows;

        if ((status & (1U << 0)) &&
            (ovf > 0) &&
            (curr < ch2_prev_capture))
        {
            ovf--;
        }

        ch2_pulses++;

        if (ch2_first_edge)
        {
            ch2_prev_capture = curr;
            ch2_first_edge = 0;
        }
        else
        {
            uint32_t ticks = Compute_Elapsed_Ticks(
                curr, ch2_prev_capture, ovf);

            if (ticks > 0)
            {
                ch2_freq_mhz = SPEED_MHZ_SCALE / ticks;
            }

            ch2_prev_capture = curr;
        }

        ch2_overflows = 0;
        clear_mask &= ~(1U << 2);
    }


    /* 3. Channel 3 Capture (PA2 / TIM2_CH3) - RPM */
    if (status & (1U << 3))
    {
        uint32_t curr = TIM2->CH3CVR & 0xFFFFUL;
        uint32_t ovf = ch3_overflows;

        if ((status & (1U << 0)) &&
            (ovf > 0) &&
            (curr < ch3_prev_capture))
        {
            ovf--;
        }

        ch3_pulses++;

        if (ch3_first_edge)
        {
            ch3_prev_capture = curr;
            ch3_first_edge = 0;
        }
        else
        {
            uint32_t ticks = Compute_Elapsed_Ticks(
                curr, ch3_prev_capture, ovf);

            if (ticks > 0)
            {
                ch3_freq_mhz = SPEED_MHZ_SCALE / ticks;
            }

            ch3_prev_capture = curr;
        }

        ch3_overflows = 0;
        clear_mask &= ~(1U << 3);
    }


    /* 4. Timer Update / Overflow (UIF) */
    if (status & (1U << 0))
    {
        ch1_overflows++;
        ch2_overflows++;
        ch3_overflows++;

        if (ch1_overflows >= SPEED_TIMEOUT_OVERFLOWS)
        {
            ch1_freq_mhz = 0;
            ch1_first_edge = 1;
        }

        if (ch2_overflows >= SPEED_TIMEOUT_OVERFLOWS)
        {
            ch2_freq_mhz = 0;
            ch2_first_edge = 1;
        }

        if (ch3_overflows >= SPEED_TIMEOUT_OVERFLOWS)
        {
            ch3_freq_mhz = 0;
            ch3_first_edge = 1;
        }

        clear_mask &= ~(1U << 0);
    }


    /* Clear only handled interrupt flags */
    if (clear_mask != 0xFFFFU)
    {
        TIM2->INTFR = clear_mask;
    }
}


/* Initialize TIM2 and all three input capture channels */
void Speed_Init(void)
{
    uint32_t psc = FUNCONF_SYSTEM_CORE_CLOCK / SPEED_TICK_HZ;

    if (psc > 0)
    {
        psc -= 1U;
    }

    /* Enable TIM2 and GPIOA clocks */
    RCC->APB1PCENR |= RCC_APB1Periph_TIM2;
    RCC->APB2PCENR |= RCC_APB2Periph_GPIOA;


    /* PA0, PA1 and PA2 -> Input with pull-up */
    GPIOA->CFGLR &= ~((0xFU << 0) |
                      (0xFU << 4) |
                      (0xFU << 8));

    GPIOA->CFGLR |=  ((0x8U << 0) |
                      (0x8U << 4) |
                      (0x8U << 8));

    GPIOA->OUTDR |= ((1U << 0) |
                     (1U << 1) |
                     (1U << 2));


    /* Stop TIM2 and configure prescaler */
    TIM2->CTLR1 &= ~(1U << 0);

    TIM2->PSC = (uint16_t)psc;
    TIM2->ATRLR = 0xFFFF;
    TIM2->CNT = 0;


    /* CH1 -> TI1 input, IC1F = 0x3 */
    TIM2->CHCTLR1 &= ~((0x3U << 0) |
                       (0x3U << 2) |
                       (0xFU << 4));

    TIM2->CHCTLR1 |= ((0x1U << 0) |
                      (0x3U << 4));


    /* CH2 -> TI2 input, IC2F = 0x3 */
    TIM2->CHCTLR1 &= ~((0x3U << 8) |
                       (0x3U << 10) |
                       (0xFU << 12));

    TIM2->CHCTLR1 |= ((0x1U << 8) |
                      (0x3U << 12));


    /* CH3 -> TI3 input, IC3F = 0x3 */
    TIM2->CHCTLR2 &= ~((0x3U << 0) |
                       (0x3U << 2) |
                       (0xFU << 4));

    TIM2->CHCTLR2 |= ((0x1U << 0) |
                      (0x3U << 4));


    /* Enable CH1, CH2 and CH3 capture on falling edge */
    TIM2->CCER &= ~((1U << 0) | (1U << 1) |
                    (1U << 4) | (1U << 5) |
                    (1U << 8) | (1U << 9));

    TIM2->CCER |=  ((1U << 0) | (1U << 1) |
                    (1U << 4) | (1U << 5) |
                    (1U << 8) | (1U << 9));


    /* Load PSC/ATRLR through update event */
    TIM2->SWEVGR |= (1U << 0);

    /* Clear update and capture flags */
    TIM2->INTFR = (uint16_t)~((1U << 0) |
                             (1U << 1) |
                             (1U << 2) |
                             (1U << 3));


    Speed_Reset();


    /* Enable update, CC1, CC2 and CC3 interrupts */
    TIM2->DMAINTENR |= ((1U << 0) |
                        (1U << 1) |
                        (1U << 2) |
                        (1U << 3));

    NVIC_EnableIRQ(TIM2_IRQn);


    /* Start TIM2 */
    TIM2->CTLR1 |= (1U << 0);
}


/* Reset frequency measurement state (not cumulative pulse counts) */
void Speed_Reset(void)
{
    uint16_t saved_ie = TIM2->DMAINTENR;

    TIM2->DMAINTENR &= ~((1U << 0) |
                         (1U << 1) |
                         (1U << 2) |
                         (1U << 3));


    ch1_prev_capture = 0;
    ch1_overflows = 0;
    ch1_freq_mhz = 0;
    ch1_first_edge = 1;

    ch2_prev_capture = 0;
    ch2_overflows = 0;
    ch2_freq_mhz = 0;
    ch2_first_edge = 1;

    ch3_prev_capture = 0;
    ch3_overflows = 0;
    ch3_freq_mhz = 0;
    ch3_first_edge = 1;


    TIM2->CNT = 0;

    TIM2->INTFR = (uint16_t)~((1U << 0) |
                             (1U << 1) |
                             (1U << 2) |
                             (1U << 3));

    TIM2->DMAINTENR = saved_ie;
}


/* Frequency getters: millihertz */
uint32_t Speed_GetCh1_mHz(void)
{
    return ch1_freq_mhz;
}

uint32_t Speed_GetCh2_mHz(void)
{
    return ch2_freq_mhz;
}

uint32_t Speed_GetCh3_mHz(void)
{
    return ch3_freq_mhz;
}


/* Pulse counter getters */
uint32_t Speed_GetCh1_Pulses(void)
{
    return ch1_pulses;
}

uint32_t Speed_GetCh2_Pulses(void)
{
    return ch2_pulses;
}

uint32_t Speed_GetCh3_Pulses(void)
{
    return ch3_pulses;
}


/* Reset cumulative pulse counters */
void Speed_Reset_Pulses(void)
{
    uint16_t saved_ie = TIM2->DMAINTENR;

    TIM2->DMAINTENR &= ~((1U << 1) |
                         (1U << 2) |
                         (1U << 3));

    ch1_pulses = 0;
    ch2_pulses = 0;
    ch3_pulses = 0;

    TIM2->DMAINTENR = saved_ie;
}


/* Convert frequency in mHz to integer RPM */
uint32_t Speed_mHzToRPM(uint32_t freq_mhz,
                        uint32_t pulses_per_rev)
{
    if (pulses_per_rev == 0)
    {
        return 0;
    }

    return (freq_mhz * 6UL) / (100UL * pulses_per_rev);
}
