
#include "ch32fun.h"
#include "ADC.h"
#include <stdint.h>
#include <stdio.h>

#define ADC_MAX             4095.0f
#define ADC_VREF            3.3f

#define NTC_SUPPLY_VOLTAGE  5.0f
#define NTC_R0              100000.0f
#define NTC_BETA            3950.0f
#define NTC_T0              298.15f
#define NTC_FIXED_RESISTOR  200000.0f

#define TPS_DIVIDER_GAIN 2.0f

static uint16_t tps_raw = 0;
static uint16_t tps_zero_raw = 0;

static uint16_t cts1_raw = 0;
static uint16_t cts2_raw = 0;
static uint16_t ect_raw  = 0;

static float cts1_celsius = 0.0f;
static float cts2_celsius = 0.0f;
static float ect_celsius  = 0.0f;

static float Fast_Ln(float x)
{
    if(x <= 0.0f)
        return -20.0f;

    int exponent = 0;

    while(x >= 2.0f)
    {
        x *= 0.5f;
        exponent++;
    }

    while(x < 1.0f)
    {
        x *= 2.0f;
        exponent--;
    }

    float z = (x - 1.0f) / (x + 1.0f);
    float z2 = z * z;

    float result =
        z
        + (z * z2) / 3.0f
        + (z * z2 * z2) / 5.0f
        + (z * z2 * z2 * z2) / 7.0f
        + (z * z2 * z2 * z2 * z2) / 9.0f
        + (z * z2 * z2 * z2 * z2 * z2) / 11.0f;

    return (2.0f * result) +
           ((float)exponent * 0.69314718056f);
}

static float NTC_ADC_To_Celsius(uint16_t adc_value)
{
    float v_adc;
    float r_ntc;
    float temperature_kelvin;

    v_adc = ((float)adc_value * ADC_VREF) / ADC_MAX;

    if(v_adc <= 0.001f)
        return 0.0f;

    r_ntc = NTC_FIXED_RESISTOR *
            ((NTC_SUPPLY_VOLTAGE / v_adc) - 1.0f);

    if(r_ntc <= 0.0f)
        return 0.0f;

    temperature_kelvin =
        1.0f /
        (
            (1.0f / NTC_T0) +
            (
                (1.0f / NTC_BETA) *
                Fast_Ln(r_ntc / NTC_R0)
            )
        );

    return temperature_kelvin - 273.15f;
}

void Temperature_ADC_Init(void)
{
    ADC_Init();
    ADC_ClearChannels();

    ADC_AddChannel(3);  // TPS - PA3
    ADC_AddChannel(4);  // CTS1 - PA4
    ADC_AddChannel(5);  // CTS2 - PA5
    ADC_AddChannel(6);  // ECT  - PA6

    ADC_SetSample(3, 7);
    ADC_SetSample(4, 7);
    ADC_SetSample(5, 7);
    ADC_SetSample(6, 7);

    ADC_Start();

    Delay_Ms(100);
    tps_zero_raw = ADC_GetValue(3);
}

void Temperature_Read(void)
{
    cts1_raw = ADC_GetValue(4);
    cts2_raw = ADC_GetValue(5);
    ect_raw  = ADC_GetValue(6);

    cts1_celsius = NTC_ADC_To_Celsius(cts1_raw);
    cts2_celsius = NTC_ADC_To_Celsius(cts2_raw);
    ect_celsius  = NTC_ADC_To_Celsius(ect_raw);
}

void TPS_Init(void)
{
    ADC_AddChannel(3);       // PA3 - TPS
    ADC_SetSample(3, 7);

    tps_zero_raw = ADC_GetValue(3);
}

uint8_t Get_TPS(void)
{
    tps_raw = ADC_GetValue(3);

    if(tps_raw <= tps_zero_raw)
    {
        return 0;
    }

    uint16_t tps_max_raw =
        (uint16_t)(((5.0f / TPS_DIVIDER_GAIN) / ADC_VREF) * ADC_MAX);

    if(tps_max_raw <= tps_zero_raw)
    {
        return 0;
    }

    uint32_t offset = (uint32_t)tps_raw - tps_zero_raw;
    uint32_t range = (uint32_t)tps_max_raw - tps_zero_raw;

    if(range == 0)
    {
        return 0;
    }

    uint32_t percent = (offset * 100UL) / range;

    if(percent > 100)
    {
        percent = 100;
    }

    return (uint8_t)percent;
}

int main(void)
{
    SystemInit();
    Temperature_ADC_Init();

    while(1)
    {
        Temperature_Read();

        uint8_t tps_percentage = Get_TPS();
        printf("TPS: %u%%\r\n", (unsigned int)tps_percentage);

        // Use tps_percentage here
        // Example: send it through UART or use it in your logic

        Delay_Ms(500);
    }

    return 0;
}