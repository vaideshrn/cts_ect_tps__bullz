#ifndef _FUNCONF_H
#define _FUNCONF_H

// Target the CH32V203 architecture
#ifndef CH32V20x
#define CH32V20x
#endif

// Set the system clock to 72MHz
#define FUNCONF_SYSTEM_CORE_CLOCK 72000000

// We will use manual UART setup to avoid SetupDebugPrintf errors
#define FUNCONF_USE_UARTPRINTF    0

#endif