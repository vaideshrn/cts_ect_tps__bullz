#include "ADC.h"
#include "ch32fun.h"
#include <stdbool.h>

#define MAX_CONFIGURED_CHANNELS 16
#define TOTAL_ADC_CHANNELS      18 // Channels 0 to 17 (including internal sensors)

static uint8_t       channelList[MAX_CONFIGURED_CHANNELS];
static uint8_t       channelCount = 0;
static volatile bool adcRunning   = false;

/* Helper: Configure target pin to Analog Input (MODE=00b, CNF=00b) */
static void ADC_PinConfig(uint8_t channel)
{
    if (channel <= 7) // PA0 - PA7 (Channels 0 - 7)
    {
        RCC->APB2PCENR |= (1 << 2);                 // Enable GPIOA clock
        GPIOA->CFGLR &= ~(0x0F << (channel * 4));   // MODE=00, CNF=00
    }
    else if (channel == 8 || channel == 9) // PB0, PB1 (Channels 8 - 9)
    {
        RCC->APB2PCENR |= (1 << 3);                 // Enable GPIOB clock
        GPIOB->CFGLR &= ~(0x0F << ((channel - 8) * 4));
    }
    else if (channel >= 10 && channel <= 15) // PC0 - PC5 (Channels 10 - 15)
    {
        RCC->APB2PCENR |= (1 << 4);                 // Enable GPIOC clock
        GPIOC->CFGLR &= ~(0x0F << ((channel - 10) * 4));
    }
    else if (channel == 16 || channel == 17)
    {
        // Internal Temp Sensor (16) and VREFINT (17) require TSVREFE power-on
        ADC1->CTLR2 |= (1 << 23);                   // TSVREFE: Enable Temp sensor & Vref
    }
}

void ADC_Init(void)
{
    /* 1. Enable ADC1 clock (Bit 9 of APB2PCENR) */
    RCC->APB2PCENR |= (1 << 9);

    /* 2. ADCCLK Prescaler: PCLK2 / 6 (bits 15:14 = 10b in CFGR0) */
    RCC->CFGR0 &= ~(0x3 << 14);
    RCC->CFGR0 |=  (0x2 << 14);

    /* 3. Power on ADC analog circuitry */
    ADC1->CTLR2 |= (1 << 0);                        // ADON = 1
    Delay_Us(10);                                   // Stabilization delay

    /* 4. Reset & run hardware calibration */
    ADC1->CTLR2 |= (1 << 3);                        // RSTCAL = 1
    while (ADC1->CTLR2 & (1 << 3));
    ADC1->CTLR2 |= (1 << 2);                        // CAL = 1
    while (ADC1->CTLR2 & (1 << 2));

    /* 5. Select software trigger (EXTSEL = 111b) and enable external trigger (EXTTRIG = 1) */
    ADC1->CTLR2 &= ~(0x07 << 17);
    ADC1->CTLR2 |=  (0x07 << 17) | (1 << 20);
}

bool ADC_AddChannel(uint8_t channel)
{
    if (channelCount >= MAX_CONFIGURED_CHANNELS || channel >= TOTAL_ADC_CHANNELS)
    {
        return false;
    }

    ADC_PinConfig(channel);
    ADC_SetSample(channel, ADC_SAMPLE_55_5);

    channelList[channelCount] = channel;
    channelCount++;
    return true;
}

void ADC_SetSample(uint8_t channel, uint8_t sampleTime)
{
    sampleTime &= 0x07;
    if (channel <= 9)
    {
        ADC1->SAMPTR2 &= ~(0x07 << (channel * 3));
        ADC1->SAMPTR2 |=  (sampleTime << (channel * 3));
    }
    else if (channel <= 17)
    {
        ADC1->SAMPTR1 &= ~(0x07 << ((channel - 10) * 3));
        ADC1->SAMPTR1 |=  (sampleTime << ((channel - 10) * 3));
    }
}

void ADC_Start(void)
{
    if (channelCount == 0) return;
    adcRunning = true;
}

void ADC_Stop(void)
{
    adcRunning = false;
    ADC1->CTLR2 &= ~(1 << 22);                      // Clear SWSTART
}

void ADC_ClearChannels(void)
{
    ADC_Stop();
    channelCount = 0;
}

uint16_t ADC_GetValue(uint8_t channel)
{
    if (channel >= TOTAL_ADC_CHANNELS)
    {
        return 0;
    }

    /* Sequence length: 1 conversion (L[3:0] in RSQR1 = 0000b) */
    ADC1->RSQR1 &= ~(0x0F << 20);

    /* Select target channel in Rank 1 */
    ADC1->RSQR3 = (channel & 0x1F);

    /* Clear status flags and start conversion */
    ADC1->STATR = 0;
    ADC1->CTLR2 |= (1 << 22);                       // SWSTART = 1

    /* Wait for End-of-Conversion (EOC, Bit 1) */
    while (!(ADC1->STATR & (1 << 1)));

    return (uint16_t)(ADC1->RDATAR & 0x0FFF);
}