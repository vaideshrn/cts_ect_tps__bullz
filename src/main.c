#include "ch32fun.h"
#include "ADC.h"
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include <stdint.h>

// Required by libm_nano.a for logf()
int *__errno(void)
{
    static int err = 0;
    return &err;
}

// --- Circuit & Thermistor Constants ---
#define R_REF       20000.0f    // 20k ohm fixed pull-up resistor
#define ADC_MAX     4095.0f     // 12-bit ADC

// --- Steinhart-Hart 3-Coefficient Constants (10k NTC @ 25°C, B3950) ---
#define SH_A        1.129148e-3f
#define SH_B        2.34125e-4f
#define SH_C        8.76741e-8f

// --- ADC Channel Definitions ---
#define CH_CTS1     4   // PA4
#define CH_CTS2     5   // PA5
#define CH_ECT      6   // PA6

// --- TPS Definitions ---
#define TPS_ADC_CHANNEL       3
#define CALIBRATION_SAMPLES   32
#define TPS_SAMPLES           16
#define TPS_ZERO_DEADBAND     25

uint16_t tps_raw = 0;
uint16_t tps_start_raw = 0;
uint8_t tps_zero_active = 1;

// ---------------- UART ----------------

void UART_Init(void)
{
    RCC->APB2PCENR |= RCC_APB2Periph_GPIOA |
                      RCC_APB2Periph_USART1;

    GPIOA->CFGHR &= ~(0xF << 4);
    GPIOA->CFGHR |= (0xB << 4);

    USART1->BRR = FUNCONF_SYSTEM_CORE_CLOCK / 9600;

    USART1->CTLR1 = USART_CTLR1_TE;
    USART1->CTLR2 = 0;
    USART1->CTLR3 = 0;

    USART1->CTLR1 |= USART_CTLR1_UE;
}

void UART_SendChar(char c)
{
    while (!(USART1->STATR & USART_STATR_TXE));

    USART1->DATAR = c;
}

int _write(int file, const char *ptr, int len)
{
    (void)file;

    for (int i = 0; i < len; i++)
        UART_SendChar(ptr[i]);

    return len;
}

// ---------------- NTC ADC INITIALIZATION & READING ----------------

void adc_init_all(void)
{
    RCC->APB2PCENR |= RCC_APB2Periph_GPIOA | RCC_APB2Periph_ADC1;
    RCC->CFGR0 = (RCC->CFGR0 & ~RCC_ADCPRE) | RCC_ADCPRE_DIV6;

    // PA4, PA5, PA6 as Analog Input (MODE = 00, CNF = 00)
    GPIOA->CFGLR &= ~((0xF << (4 * 4)) | (0xF << (5 * 4)) | (0xF << (6 * 4)));

    // Channels 4, 5, 6 sample time = 239.5 cycles (0x7)
    ADC1->SAMPTR2 &= ~((0x7 << (4 * 3)) | (0x7 << (5 * 3)) | (0x7 << (6 * 3)));
    ADC1->SAMPTR2 |=  ((0x7 << (4 * 3)) | (0x7 << (5 * 3)) | (0x7 << (6 * 3)));

    // Wake up ADC1, wait briefly, then calibrate
    ADC1->CTLR2 |= ADC_ADON;
    Delay_Ms(1);
    ADC1->CTLR2 |= ADC_RSTCAL;
    while (ADC1->CTLR2 & ADC_RSTCAL);
    ADC1->CTLR2 |= ADC_CAL;
    while (ADC1->CTLR2 & ADC_CAL);
}

float read_ntc_temp_c(uint8_t channel, float *out_adc)
{
    // Select ADC channel
    ADC1->RSQR3 = channel;

    // Dummy conversion to let the ADC mux settle after channel switch
    ADC1->CTLR2 |= ADC_ADON;
    while (!(ADC1->STATR & ADC_EOC));
    (void)ADC1->RDATAR;

    uint32_t sum = 0;
    for (int i = 0; i < 64; i++) {
        ADC1->CTLR2 |= ADC_ADON;
        while (!(ADC1->STATR & ADC_EOC));
        sum += (uint16_t)ADC1->RDATAR;
    }

    float adc_val = (float)sum / 64.0f;
    *out_adc = adc_val;

    if (adc_val <= 5.0f || adc_val >= (ADC_MAX - 5.0f)) {
        return -999.0f;
    }

    // R_ntc = R_ref * (ADC / (4095 - ADC))
    float r_ntc = R_REF * (adc_val / (ADC_MAX - adc_val));

    // 3-Coefficient Steinhart-Hart
    float ln_r  = logf(r_ntc);
    float inv_T = SH_A + (SH_B * ln_r) + (SH_C * ln_r * ln_r * ln_r);

    return (1.0f / inv_T) - 273.15f;
}

// ---------------- TPS ADC INITIALIZATION ----------------

void TPS_ADC_Init(void)
{
    ADC_Init();

    ADC_ClearChannels();

    ADC_AddChannel(TPS_ADC_CHANNEL);
    ADC_SetSample(TPS_ADC_CHANNEL, 7);

    ADC_Start();

    Delay_Ms(100);
}

// ---------------- TPS ADC RAW READING ----------------

uint16_t TPS_Read_Raw(void)
{
    uint32_t sum = 0;

    for (uint8_t i = 0; i < TPS_SAMPLES; i++)
    {
        sum += ADC_GetValue(TPS_ADC_CHANNEL);
        Delay_Ms(1);
    }

    return (uint16_t)(sum / TPS_SAMPLES);
}

// ---------------- TPS INITIAL CALIBRATION ----------------

void TPS_Calibrate_Zero(void)
{
    uint32_t sum = 0;

    printf("Calibrating... Keep throttle still\r\n");

    for (uint8_t i = 0; i < CALIBRATION_SAMPLES; i++)
    {
        sum += TPS_Read_Raw();
        Delay_Ms(5);
    }

    tps_start_raw = sum / CALIBRATION_SAMPLES;

    printf("ZERO RAW: %u\r\n",
           (unsigned int)tps_start_raw);
}

// ---------------- TPS CALCULATION ----------------

uint16_t Get_TPS(void)
{
    tps_raw = TPS_Read_Raw();

    // Calculate difference from initial position
    int32_t difference =
        (int32_t)tps_start_raw - (int32_t)tps_raw;

    // Return to zero region
    if (difference <= TPS_ZERO_DEADBAND)
    {
        tps_zero_active = 1;
        return 0;
    }

    // Outside zero region
    tps_zero_active = 0;

    // Convert difference into percentage
    uint32_t percentage =
        ((uint32_t)difference * 1000UL)
        / tps_start_raw;

    if (percentage > 1000)
        percentage = 1000;

    return (uint16_t)percentage;
}

// ---------------- MAIN ----------------

int main(void)
{
    SystemInit();

    UART_Init();

    adc_init_all();
    TPS_ADC_Init();
    Delay_Ms(100);

    printf("\r\nTPS SYSTEM STARTED\r\n");
    TPS_Calibrate_Zero();

    // Capture startup room-temp baselines
    float dummy_adc = 0.0f;
    float base_cts1 = read_ntc_temp_c(CH_CTS1, &dummy_adc);
    float base_cts2 = read_ntc_temp_c(CH_CTS2, &dummy_adc);
    float base_ect  = read_ntc_temp_c(CH_ECT,  &dummy_adc);

    while (1)
    {
        float adc_cts1 = 0.0f, adc_cts2 = 0.0f, adc_ect = 0.0f;

        float temp_cts1 = read_ntc_temp_c(CH_CTS1, &adc_cts1);
        float temp_cts2 = read_ntc_temp_c(CH_CTS2, &adc_cts2);
        float temp_ect  = read_ntc_temp_c(CH_ECT,  &adc_ect);

        int t1_x100  = (int)(temp_cts1 * 100.0f);
        int dt1_x100 = (int)((temp_cts1 - base_cts1) * 100.0f);

        int t2_x100  = (int)(temp_cts2 * 100.0f);
        int dt2_x100 = (int)((temp_cts2 - base_cts2) * 100.0f);

        int t3_x100  = (int)(temp_ect * 100.0f);
        int dt3_x100 = (int)((temp_ect - base_ect) * 100.0f);

        uint16_t tps_percentage = Get_TPS();

        printf("CTS1(PA4): %d | %d.%02d C (%s%d.%02d)  ||  "
               "CTS2(PA5): %d | %d.%02d C (%s%d.%02d)  ||  "
               "ECT(PA6): %d | %d.%02d C (%s%d.%02d)\r\n",
               (int)adc_cts1, t1_x100 / 100, abs(t1_x100 % 100), (dt1_x100 >= 0) ? "+" : "-", abs(dt1_x100 / 100), abs(dt1_x100 % 100),
               (int)adc_cts2, t2_x100 / 100, abs(t2_x100 % 100), (dt2_x100 >= 0) ? "+" : "-", abs(dt2_x100 / 100), abs(dt2_x100 % 100),
               (int)adc_ect,  t3_x100 / 100, abs(t3_x100 % 100), (dt3_x100 >= 0) ? "+" : "-", abs(dt3_x100 / 100), abs(dt3_x100 % 100));

        printf("RAW: %u | TPS: %u.%u%% | ZERO: %u\r\n",
               (unsigned int)tps_raw,
               (unsigned int)(tps_percentage / 10),
               (unsigned int)(tps_percentage % 10),
               (unsigned int)tps_zero_active);

        Delay_Ms(250);
    }

    return 0;
}