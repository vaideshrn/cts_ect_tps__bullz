
#include "ch32fun.h"
#include "ADC.h"
#include <stdio.h>
#include <stdint.h>
#define ADC_MAX 4095.0f
#define ADC_VREF 3.3f
#define TPS_DIVIDER_GAIN 2.0f

uint16_t tps_zero_raw = 0;

void TPS_Init(void)
{
    tps_zero_raw = ADC_GetValue(3);
}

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

    uint32_t offset = tps_raw - tps_zero_raw;
    uint32_t range = tps_max_raw - tps_zero_raw;

    uint32_t percent = (offset * 100UL) / range;

    if (percent > 100)
        percent = 100;

    return (uint8_t)percent;
}

// UART output
void UART_Init(void)
{
    RCC->APB2PCENR |= RCC_APB2Periph_GPIOA |
                      RCC_APB2Periph_USART1;

    GPIOA->CFGHR &= ~(0xF << 4);
    GPIOA->CFGHR |= (0xB << 4);

    USART1->BRR = FUNCONF_SYSTEM_CORE_CLOCK / 9600;

    USART1->CTLR1 = USART_CTLR1_TE;
    USART1->CTLR1 |= USART_CTLR1_UE;
}

void UART_SendChar(char c)
{
    while (!(USART1->STATR & USART_STATR_TXE));
    USART1->DATAR = c;
}

int _write(int file, const char *ptr, int len)
{
    for (int i = 0; i < len; i++)
        UART_SendChar(ptr[i]);

    return len;
}

int main(void)
{
    SystemInit();

    UART_Init();

    ADC_Init();
    ADC_ClearChannels();

    ADC_AddChannel(3);
    ADC_AddChannel(4);
    ADC_AddChannel(5);
    ADC_AddChannel(6);

    ADC_SetSample(3, 7);
    ADC_SetSample(4, 7);
    ADC_SetSample(5, 7);
    ADC_SetSample(6, 7);

    ADC_Start();

    Delay_Ms(100);

    while (1)
    {
        uint16_t tps = ADC_GetValue(3);
        uint16_t cts1 = ADC_GetValue(4);
        uint16_t cts2 = ADC_GetValue(5);
        uint16_t ect = ADC_GetValue(6);
        uint8_t tps_percentage = Get_TPS();

        printf("TPS Raw: %u | TPS: %u%%\r\n",
        ADC_GetValue(3), (unsigned int)tps_percentage);

Delay_Ms(500);

        printf("TPS: %u | CTS1: %u | CTS2: %u | ECT: %u\r\n",
               tps, cts1, cts2, ect);

        Delay_Ms(500);
    }
}
