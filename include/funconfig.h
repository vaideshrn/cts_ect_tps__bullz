#ifndef _FUNCONFIG_H
#define _FUNCONFIG_H


#define FUNCONF_USE_HSE            1
#define FUNCONF_USE_HSI            0
#define FUNCONF_USE_PLL            0
#define FUNCONF_PLL_MULTIPLIER     9
// Route printf() to USART1 (TX = PA9 on CH32V203). This also provides _write.
#define FUNCONF_USE_UARTPRINTF    1
#define FUNCONF_USE_DEBUGPRINTF   0
#define FUNCONF_UART_PRINTF_BAUD  115200
#define FUNCONF_SYSTEM_CORE_CLOCK   72000000

#endif
