#include "led.h"

volatile uint16_t brightness = 0;
volatile int8_t direction = 1;

// === INITIALIZATION ===

// void TIM1_red_Init(void)
// {
//     /* Enable Peripheral Clocks */
//     RCC->APB2PCENR |= RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO | RCC_APB2Periph_TIM1;

//     /* PA8 -> Alternate Function Push-Pull (0xB = 50MHz AF-PP) */
//     GPIOA->CFGHR &= ~(0xF << ((8 - 8) * 4));
//     GPIOA->CFGHR |=  (0xB << ((8 - 8) * 4));
// }

// void TIM1_green_Init(void)
// {
//     /* Enable Peripheral Clocks */
//     RCC->APB2PCENR |= RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO | RCC_APB2Periph_TIM1;

//     /* PA9 -> Alternate Function Push-Pull (0xB = 50MHz AF-PP) */
//     GPIOA->CFGHR &= ~(0xF << ((9 - 8) * 4));
//     GPIOA->CFGHR |=  (0xB << ((9 - 8) * 4));
// }

void TIM1_red_Init(void)
{
    RCC->APB2PCENR |= RCC_IOPAEN;
    RCC->APB2PCENR |= RCC_AFIOEN;
    RCC->APB2PCENR |= RCC_TIM1EN;
    /* PA8 -> TIM1_CH1 -> RED */
    GPIOA->CFGHR &= ~(0xF << (0 * 4));
    GPIOA->CFGHR |=  (0xB << (0 * 4));

}
void TIM1_green_Init(void)
{
    RCC->APB2PCENR |= RCC_IOPAEN;
    RCC->APB2PCENR |= RCC_AFIOEN;
    RCC->APB2PCENR |= RCC_TIM1EN;
    /* PA9 -> TIM1_CH2 -> GREEN */
    GPIOA->CFGHR &= ~(0xF << (1 * 4));
    GPIOA->CFGHR |=  (0xB << (1 * 4));
}

void TIM1_blue_Init(void)
{
    /* Enable Peripheral Clocks */
    RCC->APB2PCENR |= RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO | RCC_APB2Periph_TIM1;

    /* PA10 -> Alternate Function Push-Pull (0xB = 50MHz AF-PP) */
    GPIOA->CFGHR &= ~(0xF << ((10 - 8) * 4));
    GPIOA->CFGHR |=  (0xB << ((10 - 8) * 4));
}
// === BLINK FUNCTIONS (100% Hardware Driven) ===

void TIM1_red_Blink(void)
{
    /* Timer Configuration */
    TIM1->PSC = 14399;
    TIM1->ATRLR = 1249;

    /* 1. CH2 (Red) to Toggle (0x3), CH1 (Green) to PWM Mode 1 (0x6) */
    TIM1->CHCTLR1 &= ~((0xF << 4) | (0xF << 12));
    TIM1->CHCTLR1 |=  ((0x6 << 4) | (0x3 << 12));

    /* 2. Red toggles on compare match, Green is locked OFF (0 = HIGH) */
    TIM1->CH2CVR = 1249;
    TIM1->CH1CVR = 0;

/* 3. Reset registers, then Enable BOTH channels as Active Low.
          Now CVR = 0 will output 3.3V (LED OFF) */
    TIM1->CCER &= ~(TIM_CC1E | TIM_CC1NE | (1 << 3) | TIM_CC2E | TIM_CC2NE | (1 << 7));
    TIM1->CCER |= TIM_CC1NE | (1 << 3) | TIM_CC2NE | (1 << 7);

    /* 4. Disable CC interrupts (Blinking is handled by hardware toggle) */
    TIM1->DMAINTENR &= ~(TIM_CC1IE | TIM_CC2IE);

    /* Main Output Enable */
    TIM1->BDTR |= TIM_MOE;
    TIM1->SWEVGR |= TIM_UG;
    TIM1->CTLR1 |= TIM_CEN;
}

void TIM1_green_Blink(void)
{
    /* Timer Configuration */
    TIM1->PSC = 14399;
    TIM1->ATRLR = 1249;

    /* 1. CH1 (Green) to Toggle (0x3), CH2 (Red) to PWM Mode 1 (0x6) */
    TIM1->CHCTLR1 &= ~((0xF << 4) | (0xF << 12));
    TIM1->CHCTLR1 |=  ((0x3 << 4) | (0x6 << 12));

    /* 2. Green toggles on compare match, Red is locked OFF (0 = HIGH) */
    TIM1->CH1CVR = 1249;
    TIM1->CH2CVR = 0;

 /* 3. Reset registers, then Enable BOTH channels as Active Low.
          Now CVR = 0 will output 3.3V (LED OFF) */
    TIM1->CCER &= ~(TIM_CC1E | TIM_CC1NE | (1 << 3) | TIM_CC2E | TIM_CC2NE | (1 << 7));
    TIM1->CCER |= TIM_CC1NE | (1 << 3) | TIM_CC2NE | (1 << 7);

    /* 4. Disable CC interrupts */
    TIM1->DMAINTENR &= ~(TIM_CC1IE | TIM_CC2IE);

    /* Main Output Enable */
    TIM1->BDTR |= TIM_MOE;
    TIM1->SWEVGR |= TIM_UG;
    TIM1->CTLR1 |= TIM_CEN;
}


// === BREATHE FUNCTIONS (Hardware PWM + Software Animation) ===

void TIM1_red_Breathe(void)
{
    TIM1->PSC   = PWM_PSC;
    TIM1->ATRLR = PWM_ATRLR;

    /* 1. Configure BOTH channels for PWM Mode 1 */
    TIM1->CHCTLR1 &= ~((0xF << 4) | (0xF << 12));
    TIM1->CHCTLR1 |=  ((0x6 << 4) | (0x6 << 12));
    TIM1->CHCTLR1 |= TIM_OC1PE | TIM_OC2PE;

    brightness = 0;
    direction  = 1;
    
    /* 2. Red breathes, Green is locked OFF (0 = HIGH) */
    TIM1->CH2CVR = brightness;
    TIM1->CH1CVR = 0; 

  /* 3. Reset registers, then Enable BOTH channels as Active Low.
          Now CVR = 0 will output 3.3V (LED OFF) */
    TIM1->CCER &= ~(TIM_CC1E | TIM_CC1NE | (1 << 3) | TIM_CC2E | TIM_CC2NE | (1 << 7));
    TIM1->CCER |= TIM_CC1NE | (1 << 3) | TIM_CC2NE | (1 << 7);
    
    /* 4. Enable ONLY the Red interrupt, disable Green */
    TIM1->DMAINTENR &= ~TIM_CC1IE;
    TIM1->DMAINTENR |= TIM_CC2IE;
    
    TIM1->BDTR |= TIM_MOE;
    TIM1->CTLR1 |= TIM_ARPE;
    NVIC_EnableIRQ(TIM1_CC_IRQn);
    
    TIM1->SWEVGR |= TIM_UG;
    TIM1->CTLR1 |= TIM_CEN;
}

void TIM1_green_Breathe(void)
{
    TIM1->PSC   = PWM_PSC;
    TIM1->ATRLR = PWM_ATRLR;

    /* 1. Configure BOTH channels for PWM Mode 1 */
    TIM1->CHCTLR1 &= ~((0xF << 4) | (0xF << 12));
    TIM1->CHCTLR1 |=  ((0x6 << 4) | (0x6 << 12));
    TIM1->CHCTLR1 |= TIM_OC1PE | TIM_OC2PE;

    brightness = 0;
    direction  = 1;
    
    /* 2. Green breathes, Red is locked OFF (0 = HIGH) */
    TIM1->CH1CVR = brightness;
    TIM1->CH2CVR = 0;

    /* 3. Reset registers, then Enable BOTH channels as Active Low.
          Now CVR = 0 will output 3.3V (LED OFF) */
    TIM1->CCER &= ~(TIM_CC1E | TIM_CC1NE | (1 << 3) | TIM_CC2E | TIM_CC2NE | (1 << 7));
    TIM1->CCER |= TIM_CC1NE | (1 << 3) | TIM_CC2NE | (1 << 7);
  
    /* 4. Enable ONLY the Green interrupt, disable Red */
    TIM1->DMAINTENR &= ~TIM_CC2IE;
    TIM1->DMAINTENR |= TIM_CC1IE;
    
    TIM1->BDTR |= TIM_MOE;
    TIM1->CTLR1 |= TIM_ARPE;
    NVIC_EnableIRQ(TIM1_CC_IRQn);

    TIM1->SWEVGR |= TIM_UG;
    TIM1->CTLR1 |= TIM_CEN;
}

// === ISR ANIMATOR FOR BREATHE ===

void TIM1_CC_IRQHandler(void) __attribute__((interrupt));
void TIM1_CC_IRQHandler(void)
{
    /* Channel 1 Compare Interrupt (Green LED) */
    // FIX: Check the Flag (IF) AND the Enable Mask (IE)
    if ((TIM1->INTFR & TIM_CC1IF) && (TIM1->DMAINTENR & TIM_CC1IE))
    {
        TIM1->INTFR &= ~TIM_CC1IF;

        if (direction)
        {
            if (brightness < PWM_ATRLR)
                brightness++;
            else
                direction = 0;
        }
        else
        {
            if (brightness > 0)
                brightness--;
            else
                direction = 1;
        }

        TIM1->CH1CVR = brightness;
    }

    /* Channel 2 Compare Interrupt (Red LED) */
    // FIX: Check the Flag (IF) AND the Enable Mask (IE)
    if ((TIM1->INTFR & TIM_CC2IF) && (TIM1->DMAINTENR & TIM_CC2IE))
    {
        TIM1->INTFR &= ~TIM_CC2IF;

        if (direction)
        {
            if (brightness < PWM_ATRLR)
                brightness++;
            else
                direction = 0;
        }
        else
        {
            if (brightness > 0)
                brightness--;
            else
                direction = 1;
        }

        TIM1->CH2CVR = brightness;
    }
}