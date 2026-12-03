#include "ch32fun.h"
#include <stdio.h>
#include <stdint.h>

#define R_FIXED    22000.0f   /* 22k to 3.3V        */
#define R_NTC_25   10000.0f   /* 10k NTC at 25 C    */
#define BETA       3950.0f    /* NTC B value        */
#define STEP_C     0.05f      /* report change size */

/* natural log (no math library needed) */
static float ln(float x)
{
    int k = 0;
    while (x > 2.0f) { x *= 0.5f; k++; }
    while (x < 1.0f) { x *= 2.0f; k--; }
    float y = (x - 1.0f) / (x + 1.0f), y2 = y * y;
    return 2.0f * y * (1 + y2 * (1.0f/3 + y2 * (1.0f/5 + y2 / 7))) + k * 0.693147f;
}

static void adc_init(void)
{
    RCC->CFGR0 |= (3u << 14);                                  /* ADC clk /8  */
    RCC->APB2PCENR |= RCC_APB2Periph_GPIOA | RCC_APB2Periph_ADC1;
    GPIOA->CFGLR &= ~0xFu;                                     /* PA0 analog  */

    ADC1->SAMPTR2 = 7u;                                        /* 239.5 cyc   */
    ADC1->RSQR3   = 0;                                         /* channel 0   */
    ADC1->CTLR2   = (7u << 17) | (1u << 20) | 1u;              /* SW trig, ON */
    Delay_Us(10);
    ADC1->CTLR2 |= (1u << 3); while (ADC1->CTLR2 & (1u << 3)); /* reset cal   */
    ADC1->CTLR2 |= (1u << 2); while (ADC1->CTLR2 & (1u << 2)); /* calibrate   */
}

/* 256 samples spread over ~20 ms (one 50 Hz cycle) -> averaged 0..4095 */
static float adc_average(void)
{
    uint32_t sum = 0;
    for (int i = 0; i < 256; i++) {
        ADC1->CTLR2 |= (1u << 22);
        while (!(ADC1->STATR & (1u << 1)));
        sum += ADC1->RDATAR & 0x0FFF;
        Delay_Us(64);
    }
    return sum / 256.0f;
}

int main(void)
{
    SystemInit();
    adc_init();

    float adc  = adc_average();
    float temp = 0, ref = 0;
    int first = 1;

    while (1)
    {
        adc = adc * 0.7f + adc_average() * 0.3f;               /* smoothing   */

        float r = R_FIXED * adc / (4095.0f - adc);
        temp = 1.0f / (1.0f / 298.15f + ln(r / R_NTC_25) / BETA) - 273.15f;
        if (first) { ref = temp; first = 0; }

        int mv  = (int)(adc * 3300.0f / 4095.0f);
        int t   = (int)(temp * 100.0f + 0.5f);                 /* 2 decimals  */

        printf("V=%d mV  T=%d.%02d C  ", mv, t / 100, t % 100);

        if (temp > ref + STEP_C)      { printf("HEATING\n"); ref = temp; }
        else if (temp < ref - STEP_C) { printf("COOLING\n"); ref = temp; }
        else                            printf("stable\n");
    }
}