#include "ch32fun.h"
#include "ADC.h"
#include <stdint.h>

#define ADC_MAX             4095.0f
#define ADC_VREF            3.3f

#define NTC_SUPPLY_VOLTAGE  5.0f
#define NTC_R0              100000.0f
#define NTC_BETA            3950.0f
#define NTC_T0              298.15f
#define NTC_FIXED_RESISTOR  200000.0f

#define TPS_DIVIDER_GAIN 2.0f

/* ================= UART (USART1: TX = PA9, RX = PA10) ================= */

#define UART_BAUD 115200

static void UART_Init(void)
{
    RCC->APB2PCENR |= (1 << 2) | (1 << 14);      // GPIOA + USART1 clocks on

    GPIOA->CFGHR &= ~(0xF << 4);                 // PA9  = TX
    GPIOA->CFGHR |=  (0xB << 4);                 //        AF push pull, 50 MHz
    GPIOA->CFGHR &= ~(0xF << 8);                 // PA10 = RX
    GPIOA->CFGHR |=  (0x4 << 8);                 //        floating input

    USART1->CTLR1 = 0;
    USART1->CTLR2 = 0;                           // 1 stop bit
    USART1->CTLR3 = 0;                           // no flow control
    USART1->BRR   = (FUNCONF_SYSTEM_CORE_CLOCK + UART_BAUD / 2) / UART_BAUD;
    USART1->CTLR1 = (1 << 13) | (1 << 3) | (1 << 2);  // UE + TE + RE
}

static void UART_PutChar(char c)
{
    while (!(USART1->STATR & (1 << 7)));         // wait TXE
    USART1->DATAR = c;
}

static void UART_PutString(const char *s)
{
    while (*s) UART_PutChar(*s++);
}

static void UART_PutNumber(uint32_t n)
{
    char buf[11];
    int i = 0;
    do { buf[i++] = '0' + (n % 10); n /= 10; } while (n);
    while (i) UART_PutChar(buf[--i]);
}

static void UART_PutTemp(float t)
{
    if (t < 0.0f)
    {
        UART_PutChar('-');
        t = -t;
    }
    int32_t whole = (int32_t)t;
    int32_t frac  = (int32_t)((t - (float)whole) * 10.0f + 0.5f);
    if (frac >= 10)
    {
        whole++;
        frac = 0;
    }
    UART_PutNumber((uint32_t)whole);
    UART_PutChar('.');
    UART_PutNumber((uint32_t)frac);
}

/* ===================================================================== */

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
    UART_Init();
    UART_PutString("\r\nUART OK\r\n");

    Temperature_ADC_Init();

    UART_PutString("TPS monitor started\r\n");
    UART_PutString("TPS zero raw: ");
    UART_PutNumber(tps_zero_raw);
    UART_PutString("\r\n");

    while(1)
    {
        Temperature_Read();

        uint8_t tps_percentage = Get_TPS();

        UART_PutString("TPS: ");
        UART_PutNumber(tps_percentage);
        UART_PutString("% (raw ");
        UART_PutNumber(tps_raw);
        UART_PutString(") | CTS1: ");
        UART_PutTemp(cts1_celsius);
        UART_PutString("C | CTS2: ");
        UART_PutTemp(cts2_celsius);
        UART_PutString("C | ECT: ");
        UART_PutTemp(ect_celsius);
        UART_PutString("C\r\n");

        Delay_Ms(500);
    }

    return 0;
}