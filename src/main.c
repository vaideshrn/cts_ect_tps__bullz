
#include "ch32fun.h"
#include "ADC.h"
#include <stdint.h>
#include <stdio.h>

// ---------------- ADC CONFIGURATION ----------------

#define ADC_MAX             4095.0f
#define ADC_VREF            3.3f

// ---------------- NTC CONFIGURATION ----------------

#define NTC_SUPPLY_VOLTAGE  5.0f
#define NTC_R0              100000.0f
#define NTC_BETA            3950.0f
#define NTC_T0              298.15f
#define NTC_FIXED_RESISTOR  200000.0f

// ---------------- TPS CONFIGURATION ----------------

#define TPS_DIVIDER_GAIN    2.0f

uint16_t tps_zero_raw = 0;


// ---------------- UART INITIALIZATION ----------------

void UART_Init(void)
{
    RCC->APB2PCENR |= RCC_APB2Periph_GPIOA |
                      RCC_APB2Periph_USART1;

    // PA9 = USART1 TX
    GPIOA->CFGHR &= ~(0xF << 4);
    GPIOA->CFGHR |=  (0xB << 4);

    // 9600 baud
    USART1->BRR = FUNCONF_SYSTEM_CORE_CLOCK / 9600;

    USART1->CTLR1 = USART_CTLR1_TE;
    USART1->CTLR2 = 0;
    USART1->CTLR3 = 0;

    USART1->CTLR1 |= USART_CTLR1_UE;
}


// ---------------- UART TRANSMISSION ----------------

void UART_SendChar(char c)
{
    while (!(USART1->STATR & USART_STATR_TXE));

    USART1->DATAR = c;
}

int _write(int file, const char *ptr, int len)
{
    for (int i = 0; i < len; i++)
    {
        UART_SendChar(ptr[i]);
    }

    return len;
}


// ---------------- FAST LOGARITHM ----------------

static float Fast_Ln(float x)
{
    if (x <= 0.0f)
        return -20.0f;

    int exponent = 0;

    while (x >= 2.0f)
    {
        x *= 0.5f;
        exponent++;
    }

    while (x < 1.0f)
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


// ---------------- NTC TEMPERATURE CONVERSION ----------------

float NTC_To_Celsius(uint16_t adc_value)
{
    float voltage;
    float resistance;
    float temperature_kelvin;

    voltage = ((float)adc_value * ADC_VREF) / ADC_MAX;

    if (voltage <= 0.001f)
        return 0.0f;

    resistance = NTC_FIXED_RESISTOR *
                 ((NTC_SUPPLY_VOLTAGE / voltage) - 1.0f);

    if (resistance <= 0.0f)
        return 0.0f;

    temperature_kelvin =
        1.0f /
        (
            (1.0f / NTC_T0) +
            (
                (1.0f / NTC_BETA) *
                Fast_Ln(resistance / NTC_R0)
            )
        );

    return temperature_kelvin - 273.15f;
}


// ---------------- ADC INITIALIZATION ----------------

void ADC_Setup(void)
{
    ADC_Init();

    ADC_ClearChannels();

    ADC_AddChannel(3);  // TPS - PA3
    ADC_AddChannel(4);  // CTS1 - PA4
    ADC_AddChannel(5);  // CTS2 - PA5
    ADC_AddChannel(6);  // ECT - PA6

    ADC_SetSample(3, 7);
    ADC_SetSample(4, 7);
    ADC_SetSample(5, 7);
    ADC_SetSample(6, 7);

    ADC_Start();

    Delay_Ms(100);
}


// ---------------- TPS INITIALIZATION ----------------

void TPS_Init(void)
{
    tps_zero_raw = ADC_GetValue(3);
}


// ---------------- TPS PERCENTAGE ----------------

uint8_t Get_TPS(void)
{
    uint16_t tps_raw = ADC_GetValue(3);

    uint16_t tps_max_raw =
        (uint16_t)(((5.0f / TPS_DIVIDER_GAIN) /
        ADC_VREF) * ADC_MAX);

    if (tps_raw <= tps_zero_raw)
        return 0;

    if (tps_max_raw <= tps_zero_raw)
        return 0;

    uint32_t offset = (uint32_t)tps_raw - tps_zero_raw;

    uint32_t range = (uint32_t)tps_max_raw - tps_zero_raw;

    if (range == 0)
        return 0;

    uint32_t percent = (offset * 100UL) / range;

    if (percent > 100)
        percent = 100;

    return (uint8_t)percent;
}


// ---------------- MAIN PROGRAM ----------------

int main(void)
{
    SystemInit();

    // Initialize UART
    UART_Init();

    // Initialize ADC
    ADC_Setup();

    // Calibrate TPS zero position
    TPS_Init();

    printf("\r\nSensor Monitoring Started\r\n");

    while (1)
    {
        // Read raw ADC values
        uint16_t tps_raw = ADC_GetValue(3);
        uint16_t cts1_raw = ADC_GetValue(4);
        uint16_t cts2_raw = ADC_GetValue(5);
        uint16_t ect_raw = ADC_GetValue(6);

        // Calculate TPS percentage
        uint8_t tps_percentage = Get_TPS();

        // Convert temperatures
        float cts1_temp = NTC_To_Celsius(cts1_raw);
        float cts2_temp = NTC_To_Celsius(cts2_raw);
        float ect_temp = NTC_To_Celsius(ect_raw);

        // Print sensor values
        printf("TPS: %u%% | CTS1: %.2f C | CTS2: %.2f C | ECT: %.2f C\r\n",
               (unsigned int)tps_percentage,
               (double)cts1_temp,
               (double)cts2_temp,
               (double)ect_temp);

        Delay_Ms(500);
    }

    return 0;
}
