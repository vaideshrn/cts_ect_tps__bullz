#include "ch32fun.h"
#include "ADC.h"
#include "clock.h"
#include "uart.h"
#include "speed.h"
#include "bsp.h"
#include "led.h"

#include <stdint.h>
#include <stdio.h>
#include <math.h>
#include <stdlib.h>

// Required by libm_nano.a for logf()
int *__errno(void)
{
    static int err = 0;
    return &err;
}

/* CAN IDs for Node 2 (Powertrain) */
#define CAN_ID_COOLING           0x02U
#define CAN_ID_POWERTRAIN        0x12U

/* Flow sensor calibration (mL per pulse x 1000) */
#define CFR_ML_PER_PULSE_X1000   2222ULL
#define FFR_ML_PER_PULSE_X1000   460ULL

/* RPM calibration */
#define RPM_PULSES_PER_REV       1UL

/* Filter configuration */
#define MEDIAN_WINDOW_SIZE       5U

/* EMA alpha = 0.4 = 2/5 */
#define EMA_ALPHA_NUMERATOR      2UL
#define EMA_ALPHA_DENOMINATOR    5UL

// --- Circuit & Thermistor Constants ---
#define R_REF       20000.0f
#define ADC_MAX     4095.0f

// --- Steinhart-Hart Constants ---
#define SH_A        1.129148e-3f
#define SH_B        2.34125e-4f
#define SH_C        8.76741e-8f

// --- ADC Channel Definitions ---
#define CH_CTS1     4
#define CH_CTS2     5
#define CH_ECT      6

// --- TPS Definitions ---
#define TPS_ADC_CHANNEL       3
#define TPS_SAMPLES           16

uint16_t tps_raw = 0;
uint8_t tps_zero_active = 1;

/* Millisecond counter */
volatile uint32_t g_ms_ticks = 0;

/* Double-buffered telemetry frames */
static volatile CAN_Frame_t can_tx_buffers[2][2];
static volatile uint8_t can_active_buffer = 0U;


/* =====================================================
   SYSTICK
   ===================================================== */

void SysTick_Handler(void) __attribute__((interrupt));

void SysTick_Handler(void)
{
    SysTick->SR = 0;
    g_ms_ticks++;
}

static void App_SysTick_Init(void)
{
    SysTick->CTLR = 0;
    SysTick->SR   = 0;
    SysTick->CNT  = 0;

    SysTick->CMP = (72000000U / 1000U) - 1U;

    NVIC_EnableIRQ(SysTick_IRQn);

    SysTick->CTLR = (1U << 0) |
                    (1U << 1) |
                    (1U << 2) |
                    (1U << 3);
}

/*
   Millisecond delay based on g_ms_ticks.
   Replaces ch32fun Delay_Ms(), which needs a free-running
   SysTick and would hang once App_SysTick_Init() has run.
   Only valid after App_SysTick_Init().
*/
static void App_Delay_Ms(uint32_t ms)
{
    uint32_t start = g_ms_ticks;

    while ((g_ms_ticks - start) <= ms)
    {
    }
}


/* =====================================================
   UART (printf routed through uart.c)
   ===================================================== */

int _write(int file, const char *ptr, int len)
{
    (void)file;

    char chunk[65];
    int sent = 0;

    while (sent < len)
    {
        int n = len - sent;

        if (n > 64)
            n = 64;

        for (int i = 0; i < n; i++)
            chunk[i] = ptr[sent + i];

        chunk[n] = '\0';

        print_string(chunk);

        sent += n;
    }

    return len;
}


/* =====================================================
   NTC ADC INITIALIZATION
   ===================================================== */

void adc_init_all(void)
{
    RCC->APB2PCENR |= RCC_APB2Periph_GPIOA | RCC_APB2Periph_ADC1;
    RCC->CFGR0 = (RCC->CFGR0 & ~RCC_ADCPRE) | RCC_ADCPRE_DIV6;

    GPIOA->CFGLR &= ~((0xF << (4 * 4)) |
                      (0xF << (5 * 4)) |
                      (0xF << (6 * 4)));

    ADC1->SAMPTR2 &= ~((0x7 << (4 * 3)) |
                       (0x7 << (5 * 3)) |
                       (0x7 << (6 * 3)));

    ADC1->SAMPTR2 |=  ((0x7 << (4 * 3)) |
                       (0x7 << (5 * 3)) |
                       (0x7 << (6 * 3)));

    ADC1->CTLR2 |= ADC_ADON;
    App_Delay_Ms(1);

    ADC1->CTLR2 |= ADC_RSTCAL;
    while (ADC1->CTLR2 & ADC_RSTCAL);

    ADC1->CTLR2 |= ADC_CAL;
    while (ADC1->CTLR2 & ADC_CAL);
}


/* =====================================================
   NTC READING
   ===================================================== */

float read_ntc_temp_c(uint8_t channel, float *out_adc)
{
    ADC1->RSQR3 = channel;

    ADC1->CTLR2 |= ADC_ADON;
    while (!(ADC1->STATR & ADC_EOC));
    (void)ADC1->RDATAR;

    uint32_t sum = 0;

    for (int i = 0; i < 64; i++)
    {
        ADC1->CTLR2 |= ADC_ADON;
        while (!(ADC1->STATR & ADC_EOC));
        sum += (uint16_t)ADC1->RDATAR;
    }

    float adc_val = (float)sum / 64.0f;
    *out_adc = adc_val;

    if (adc_val <= 5.0f || adc_val >= (ADC_MAX - 5.0f))
    {
        return -999.0f;
    }

    float r_ntc = R_REF * (adc_val / (ADC_MAX - adc_val));

    float ln_r = logf(r_ntc);

    float inv_T = SH_A +
                  (SH_B * ln_r) +
                  (SH_C * ln_r * ln_r * ln_r);

    return (1.0f / inv_T) - 273.15f;
}


/* =====================================================
   TPS ADC INITIALIZATION
   ===================================================== */

void TPS_ADC_Init(void)
{
    ADC_Init();

    ADC_ClearChannels();

    ADC_AddChannel(TPS_ADC_CHANNEL);
    ADC_SetSample(TPS_ADC_CHANNEL, 7);

    ADC_Start();

    App_Delay_Ms(100);
}


/* =====================================================
   TPS RAW READING
   ===================================================== */

uint16_t TPS_Read_Raw(void)
{
    uint32_t sum = 0;

    for (uint8_t i = 0; i < TPS_SAMPLES; i++)
    {
        sum += ADC_GetValue(TPS_ADC_CHANNEL);
        App_Delay_Ms(1);
    }

    return (uint16_t)(sum / TPS_SAMPLES);
}


/* =====================================================
   TPS CALCULATION
   ===================================================== */

uint16_t Get_TPS(void)
{
    tps_raw = TPS_Read_Raw();

    // Fixed zero-position range
    if (tps_raw >= 3845)
    {
        tps_zero_active = 1;
        return 0;
    }

    tps_zero_active = 0;

    // Fixed reference: 3845
    int32_t difference = 3845 - (int32_t)tps_raw;

    uint32_t percentage =
        ((uint32_t)difference * 1000UL) / 3845;

    if (percentage > 1000)
        percentage = 1000;

    return (uint16_t)percentage;
}


/* =====================================================
   GEAR SENSOR GPIO INITIALIZATION
   ===================================================== */

/*
   PB10 = Gear 1
   PB11 = Gear 2
   PB12 = Gear 3
   PB13 = Gear 4
   PB14 = Gear 5
   PB15 = Gear 6

   All pins are configured as input pull-up.
*/

static void Gear_GPIO_Init(void)
{
    /* Enable GPIOB clock */
    RCC->APB2PCENR |= RCC_APB2Periph_GPIOB;

    /* Configure PB10-PB15 as input pull-up/pull-down */
    GPIOB->CFGHR &= ~(
        (0xFU << 8)  |
        (0xFU << 12) |
        (0xFU << 16) |
        (0xFU << 20) |
        (0xFU << 24) |
        (0xFU << 28)
    );

    GPIOB->CFGHR |= (
        (0x8U << 8)  |
        (0x8U << 12) |
        (0x8U << 16) |
        (0x8U << 20) |
        (0x8U << 24) |
        (0x8U << 28)
    );

    /* Select pull-up for all six pins */
    GPIOB->OUTDR |= (
        (1U << 10) |
        (1U << 11) |
        (1U << 12) |
        (1U << 13) |
        (1U << 14) |
        (1U << 15)
    );
}


/* =====================================================
   GEAR READING
   ===================================================== */

static uint8_t Get_Gear(void)
{
    uint8_t low_count = 0;
    uint8_t gear = 0;

    uint32_t pins = GPIOB->INDR;

    if (!(pins & (1U << 10)))
    {
        low_count++;
        gear = 1;
    }

    if (!(pins & (1U << 11)))
    {
        low_count++;
        gear = 2;
    }

    if (!(pins & (1U << 12)))
    {
        low_count++;
        gear = 3;
    }

    if (!(pins & (1U << 13)))
    {
        low_count++;
        gear = 4;
    }

    if (!(pins & (1U << 14)))
    {
        low_count++;
        gear = 5;
    }

    if (!(pins & (1U << 15)))
    {
        low_count++;
        gear = 6;
    }

    if (low_count == 0)
        return 0;       /* Neutral */

    if (low_count > 1)
        return 255;     /* Error */

    return gear;
}


/* =====================================================
   MOVING MEDIAN FILTER
   ===================================================== */

typedef struct
{
    uint32_t samples[MEDIAN_WINDOW_SIZE];
    uint8_t index;
    uint8_t count;

} MedianFilter;


static uint32_t MedianFilter_Update(
    MedianFilter *filter,
    uint32_t new_sample)
{
    uint32_t sorted[MEDIAN_WINDOW_SIZE];

    filter->samples[filter->index] = new_sample;

    filter->index++;

    if (filter->index >= MEDIAN_WINDOW_SIZE)
    {
        filter->index = 0;
    }

    if (filter->count < MEDIAN_WINDOW_SIZE)
    {
        filter->count++;
    }

    for (uint8_t i = 0; i < filter->count; i++)
    {
        sorted[i] = filter->samples[i];
    }

    /* Insertion sort */
    for (uint8_t i = 1; i < filter->count; i++)
    {
        uint32_t key = sorted[i];
        int j = (int)i - 1;

        while (j >= 0 && sorted[j] > key)
        {
            sorted[j + 1] = sorted[j];
            j--;
        }

        sorted[j + 1] = key;
    }

    /* Find median */
    if (filter->count % 2U == 1U)
    {
        return sorted[filter->count / 2U];
    }
    else
    {
        uint64_t middle_sum =
            (uint64_t)sorted[filter->count / 2U] +
            sorted[(filter->count / 2U) - 1U];

        return (uint32_t)(middle_sum / 2ULL);
    }
}


/* =====================================================
   FIRST ORDER EMA FILTER
   ===================================================== */

typedef struct
{
    uint32_t previous_output;
    uint8_t initialized;

} EMAFilter;


static uint32_t EMAFilter_Update(
    EMAFilter *filter,
    uint32_t new_sample)
{
    if (!filter->initialized)
    {
        filter->previous_output = new_sample;
        filter->initialized = 1;

        return new_sample;
    }

    /*
       EMA equation:

       Output = 0.4 * Input + 0.6 * Previous Output

       Integer implementation:

       Output = (2 * Input + 3 * Previous Output) / 5
    */

    if (new_sample == 0U)
    {
        filter->previous_output = 0U;
        return 0U;
    }

    uint64_t result =
        (uint64_t)EMA_ALPHA_NUMERATOR * new_sample +
        (uint64_t)(EMA_ALPHA_DENOMINATOR -
                   EMA_ALPHA_NUMERATOR) *
                   filter->previous_output;

    result += EMA_ALPHA_DENOMINATOR / 2U;

    result /= EMA_ALPHA_DENOMINATOR;

    filter->previous_output = (uint32_t)result;

    return filter->previous_output;
}


/* =====================================================
   FLOW CALCULATIONS
   ===================================================== */

static uint32_t Freq_mHz_To_Flow_mL_Per_Min_x1000(
    uint32_t freq_mhz,
    uint64_t ml_per_pulse_x1000)
{
    if (freq_mhz == 0U)
    {
        return 0U;
    }

    uint64_t scaled =
        ((uint64_t)freq_mhz * 6ULL *
         ml_per_pulse_x1000) / 100ULL;

    return (uint32_t)scaled;
}


static uint32_t Pulses_To_Volume_mL_x1000(
    uint32_t pulses,
    uint64_t ml_per_pulse_x1000)
{
    uint64_t total =
        (uint64_t)pulses * ml_per_pulse_x1000;

    return (uint32_t)total;
}


/* =====================================================
   CAN TELEMETRY PACKING
   ===================================================== */

static uint8_t Flow_To_CAN_Byte(uint32_t flow_mlpm_x1000)
{
    uint32_t whole_mlpm = (flow_mlpm_x1000 + 500U) / 1000U;

    if (whole_mlpm > 255U)
        whole_mlpm = 255U;

    return (uint8_t)whole_mlpm;
}


static uint16_t CAN_To_BigEndian16(uint16_t value)
{
    return (uint16_t)__builtin_bswap16(value);
}


/*
   Temperature in deg C to signed CAN value, scale x10
   (0.1 deg C per bit). Sensor fault (-999.0) becomes -9990.
*/
static int16_t Temp_To_CAN_x10(float temp_c)
{
    float scaled = temp_c * 10.0f;

    scaled += (scaled >= 0.0f) ? 0.5f : -0.5f;

    if (scaled > 32767.0f)
        scaled = 32767.0f;

    if (scaled < -32768.0f)
        scaled = -32768.0f;

    return (int16_t)scaled;
}


/*
   Updates both CAN frames.

   COOLING (0x02):
   - Coolant flow
   - Fuel flow
   - Inlet temperature  (CTS1, deg C x10)
   - Outlet temperature (CTS2, deg C x10)

   POWERTRAIN (0x12):
   - Battery voltage
   - Gear
   - ECT (deg C x10)
   - RPM
*/

static void CAN_UpdateTelemetry(
    uint32_t cfr_mlpm_x1000,
    uint32_t ffr_mlpm_x1000,
    uint32_t rpm,
    uint8_t gear,
    int16_t inlet_temp_x10,
    int16_t outlet_temp_x10,
    int16_t ect_x10)
{
    uint8_t write_index = (uint8_t)(can_active_buffer ^ 1U);

    volatile CAN_Frame_t *cooling =
        &can_tx_buffers[write_index][0];

    volatile CAN_Frame_t *powertrain =
        &can_tx_buffers[write_index][1];


    /* CAN ID 0x02: COOLING */

    cooling->id = CAN_ID_COOLING;
    cooling->dlc = 6U;

    cooling->data.COOLING_0X02.coolant_flow =
        Flow_To_CAN_Byte(cfr_mlpm_x1000);

    cooling->data.COOLING_0X02.fuel_flow =
        Flow_To_CAN_Byte(ffr_mlpm_x1000);

    /* CTS1 = inlet, CTS2 = outlet */
    cooling->data.COOLING_0X02.inlet_temp =
        CAN_To_BigEndian16((uint16_t)inlet_temp_x10);

    cooling->data.COOLING_0X02.outlet_temp =
        CAN_To_BigEndian16((uint16_t)outlet_temp_x10);


    /* CAN ID 0x12: POWERTRAIN */

    powertrain->id = CAN_ID_POWERTRAIN;
    powertrain->dlc = 6U;

    /* Battery voltage sensor not integrated yet */
    powertrain->data.POWERTRAIN_0X12.battery_v = 0U;

    /* Gear sensor */
    powertrain->data.POWERTRAIN_0X12.gear = gear;

    /* ECT sensor */
    powertrain->data.POWERTRAIN_0X12.ect =
        CAN_To_BigEndian16((uint16_t)ect_x10);

    if (rpm > 65535U)
        rpm = 65535U;

    powertrain->data.POWERTRAIN_0X12.rpm =
        CAN_To_BigEndian16((uint16_t)rpm);


    /* Publish completed frames */
    can_active_buffer = write_index;
}


/* =====================================================
   MAIN
   ===================================================== */
/* =====================================================
   MAIN
   ===================================================== */

volatile int can_cooling_result = -99;
volatile int can_powertrain_result = -99;
volatile uint32_t can_rx_count = 0U;
volatile uint32_t can_sync_count = 0U;

/* =====================================================
   MAIN
   ===================================================== */

int main(void)
{
    char tx_buf[192];

    uint32_t last_print_ms = 0;

    /* Three moving median filters */
    MedianFilter cfr_median = {0};
    MedianFilter ffr_median = {0};
    MedianFilter rpm_median = {0};

    /* Three EMA filters */
    EMAFilter cfr_ema = {0};
    EMAFilter ffr_ema = {0};
    EMAFilter rpm_ema = {0};

    SystemInit();

    Clock_Init();

    uart_init();

    print_string(
        "CH32V203 Telemetry Started "
        "(CFR=PA0, FFR=PA1, RPM=PA2, UART1=PA9/PA10)\r\n"
    );

    App_SysTick_Init();

    /* NTC and TPS ADC (needs App_SysTick_Init for delays) */
    adc_init_all();
    TPS_ADC_Init();

    App_Delay_Ms(100);

    printf("\r\nTPS SYSTEM STARTED\r\n");

    // Capture startup room-temperature baselines
    float dummy_adc = 0.0f;

    float base_cts1 = read_ntc_temp_c(CH_CTS1, &dummy_adc);
    float base_cts2 = read_ntc_temp_c(CH_CTS2, &dummy_adc);
    float base_ect  = read_ntc_temp_c(CH_ECT,  &dummy_adc);

    Speed_Init();

    /* Initialize gear sensor GPIO */
    Gear_GPIO_Init();

    /* Set valid CAN headers before enabling RX interrupt */
    for (uint8_t i = 0U; i < 2U; i++)
    {
        can_tx_buffers[i][0].id = CAN_ID_COOLING;
        can_tx_buffers[i][0].dlc = 6U;

        can_tx_buffers[i][1].id = CAN_ID_POWERTRAIN;
        can_tx_buffers[i][1].dlc = 6U;
    }

    /* Initialize CAN/BSP. Ensure BSP_Init does NOT configure PB10-PB15
       as LED outputs; these pins are reserved for the gear inputs. */
    BSP_Init();

    while (1)
    {
        uint32_t now_ms = g_ms_ticks;

        /* 100 ms sampling interval = 10 Hz */
        if ((now_ms - last_print_ms) >= 100U)
        {
            last_print_ms = now_ms;

            /* -----------------------------------------
               1. READ RAW FREQUENCIES
               ----------------------------------------- */

            uint32_t cfr_raw = Speed_GetCh1_mHz();
            uint32_t ffr_raw = Speed_GetCh2_mHz();
            uint32_t rpm_raw = Speed_GetCh3_mHz();

            /* -----------------------------------------
               2. APPLY MOVING MEDIAN FILTER
               ----------------------------------------- */

            uint32_t cfr_median_out =
                MedianFilter_Update(&cfr_median, cfr_raw);

            uint32_t ffr_median_out =
                MedianFilter_Update(&ffr_median, ffr_raw);

            uint32_t rpm_median_out =
                MedianFilter_Update(&rpm_median, rpm_raw);

            /* -----------------------------------------
               3. APPLY EMA FILTER
               ----------------------------------------- */

            uint32_t cfr_mhz =
                EMAFilter_Update(&cfr_ema, cfr_median_out);

            uint32_t ffr_mhz =
                EMAFilter_Update(&ffr_ema, ffr_median_out);

            uint32_t rpm_mhz =
                EMAFilter_Update(&rpm_ema, rpm_median_out);

            /* -----------------------------------------
               4. READ PULSE COUNTS
               ----------------------------------------- */

            uint32_t cfr_pulses = Speed_GetCh1_Pulses();
            uint32_t ffr_pulses = Speed_GetCh2_Pulses();
            uint32_t rpm_pulses = Speed_GetCh3_Pulses();

            /* -----------------------------------------
               5. CALCULATE RPM
               ----------------------------------------- */

            uint32_t rpm =
                Speed_mHzToRPM(rpm_mhz, RPM_PULSES_PER_REV);

            /* -----------------------------------------
               6. CALCULATE FLOW RATES
               ----------------------------------------- */

            uint32_t cfr_mlpm_x1000 =
                Freq_mHz_To_Flow_mL_Per_Min_x1000(
                    cfr_mhz,
                    CFR_ML_PER_PULSE_X1000
                );

            uint32_t ffr_mlpm_x1000 =
                Freq_mHz_To_Flow_mL_Per_Min_x1000(
                    ffr_mhz,
                    FFR_ML_PER_PULSE_X1000
                );

            /* -----------------------------------------
               7. CALCULATE TOTAL VOLUME
               ----------------------------------------- */

            uint32_t cfr_vol_x1000 =
                Pulses_To_Volume_mL_x1000(
                    cfr_pulses,
                    CFR_ML_PER_PULSE_X1000
                );

            uint32_t ffr_vol_x1000 =
                Pulses_To_Volume_mL_x1000(
                    ffr_pulses,
                    FFR_ML_PER_PULSE_X1000
                );

            /* -----------------------------------------
               8. READ GEAR
               ----------------------------------------- */

            uint8_t gear = Get_Gear();

            /* -----------------------------------------
               9. READ NTC TEMPERATURES AND TPS
               ----------------------------------------- */

            float adc_cts1 = 0.0f;
            float adc_cts2 = 0.0f;
            float adc_ect  = 0.0f;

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

            /* -----------------------------------------
               10. UPDATE CAN TELEMETRY BUFFERS
               ----------------------------------------- */

            CAN_UpdateTelemetry(
                cfr_mlpm_x1000,
                ffr_mlpm_x1000,
                rpm,
                gear,
                Temp_To_CAN_x10(temp_cts1),
                Temp_To_CAN_x10(temp_cts2),
                Temp_To_CAN_x10(temp_ect)
            );

            /* -----------------------------------------
               11. UART OUTPUT
               ----------------------------------------- */

            snprintf(
                tx_buf,
                sizeof(tx_buf),

                "RPM: %lu (%lu.%03lu Hz, P:%lu) | "
                "GEAR: %u | "
                "CFR: %lu.%03lu mL/min (V:%lu.%03lu mL, P:%lu) | "
                "FFR: %lu.%03lu mL/min (V:%lu.%03lu mL, P:%lu)\r\n",

                (unsigned long)rpm,

                (unsigned long)(rpm_mhz / 1000U),
                (unsigned long)(rpm_mhz % 1000U),
                (unsigned long)rpm_pulses,

                (unsigned int)gear,

                (unsigned long)(cfr_mlpm_x1000 / 1000U),
                (unsigned long)(cfr_mlpm_x1000 % 1000U),
                (unsigned long)(cfr_vol_x1000 / 1000U),
                (unsigned long)(cfr_vol_x1000 % 1000U),
                (unsigned long)cfr_pulses,

                (unsigned long)(ffr_mlpm_x1000 / 1000U),
                (unsigned long)(ffr_mlpm_x1000 % 1000U),
                (unsigned long)(ffr_vol_x1000 / 1000U),
                (unsigned long)(ffr_vol_x1000 % 1000U),
                (unsigned long)ffr_pulses
            );

            print_string(tx_buf);

            printf("CTS1(PA4): %d | %d.%02d C (%s%d.%02d)  ||  "
                   "CTS2(PA5): %d | %d.%02d C (%s%d.%02d)  ||  "
                   "ECT(PA6): %d | %d.%02d C (%s%d.%02d)\r\n",

                   (int)adc_cts1,
                   t1_x100 / 100, abs(t1_x100 % 100),
                   (dt1_x100 >= 0) ? "+" : "-",
                   abs(dt1_x100 / 100), abs(dt1_x100 % 100),

                   (int)adc_cts2,
                   t2_x100 / 100, abs(t2_x100 % 100),
                   (dt2_x100 >= 0) ? "+" : "-",
                   abs(dt2_x100 / 100), abs(dt2_x100 % 100),

                   (int)adc_ect,
                   t3_x100 / 100, abs(t3_x100 % 100),
                   (dt3_x100 >= 0) ? "+" : "-",
                   abs(dt3_x100 / 100), abs(dt3_x100 % 100));

            printf("RAW: %u | TPS: %u.%u%% | ZERO: %u\r\n",
                   (unsigned int)tps_raw,
                   (unsigned int)(tps_percentage / 10),
                   (unsigned int)(tps_percentage % 10),
                   (unsigned int)tps_zero_active);

            printf("CAN RX:%lu SYNC:%lu C_RES:%d P_RES:%d ERRSR:0x%08lX\r\n",
                   (unsigned long)can_rx_count,
                   (unsigned long)can_sync_count,
                   can_cooling_result,
                   can_powertrain_result,
                   (unsigned long)CAN1->ERRSR);
        }
    }

    return 0;
}


/* =====================================================
   CAN RX0 INTERRUPT
   Master synchronization trigger: standard ID 0x000
   Sends BOTH telemetry frames:
     0x02 = Cooling
     0x12 = Powertrain
   ===================================================== */

void USB_LP_CAN1_RX0_IRQHandler(void) __attribute__((interrupt));

void USB_LP_CAN1_RX0_IRQHandler(void)
{
    uint32_t guard = 0U;

    while ((CAN1->RFIFO0 & CAN_RFIFO0_FMP0) && (guard < 16U))
    {
        CAN_Frame_t rx_frame = {0};
        guard++;

        CAN_Receive(&rx_frame, FIFO);
        can_rx_count++;

        if (rx_frame.id == SYNC_PULSE)
        {
            CAN_Frame_t cooling = {0};
            CAN_Frame_t powertrain = {0};

            last_sync_time = system_ms;
            can_sync_count++;

            uint8_t active = can_active_buffer;

            cooling.id = can_tx_buffers[active][0].id;
            cooling.dlc = can_tx_buffers[active][0].dlc;
            cooling.data.words[0] = can_tx_buffers[active][0].data.words[0];
            cooling.data.words[1] = can_tx_buffers[active][0].data.words[1];

            powertrain.id = can_tx_buffers[active][1].id;
            powertrain.dlc = can_tx_buffers[active][1].dlc;
            powertrain.data.words[0] = can_tx_buffers[active][1].data.words[0];
            powertrain.data.words[1] = can_tx_buffers[active][1].data.words[1];

            can_cooling_result = CAN_Transmit(&cooling);
            can_powertrain_result = CAN_Transmit(&powertrain);
        }
    }

    if (CAN1->RFIFO0 & CAN_RFIFO0_FMP0)
    {
        CAN1->RFIFO0 |= CAN_RFIFO0_RFOM0;
    }
}