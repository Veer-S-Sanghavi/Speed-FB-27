/*
 * A3144 Hall sensor speed input for CH32V203C6T6
 *
 * PA0 / TIM2_CH1:
 *   A3144 OUT -> PA0
 *   A3144 GND -> board GND
 *   A3144 VCC -> suitable sensor supply (commonly 5 V)
 *   4.7k-10k pull-up from OUT to 3.3 V
 *
 * A3144 has an open-collector output. The pull-up makes the inactive
 * output HIGH; when the magnet's south pole activates the sensor, OUT
 * is pulled LOW. We capture falling edges.
 *
 * Timer runs at 1 MHz. The 16-bit timer overflows every 65.536 ms.
 * A software overflow counter extends the timestamp, allowing long
 * intervals between pulses and therefore low-speed measurement.
 */

#include <stdint.h>
#include "ch32fun.h"
#include "speed.h"

#define RCC_APB1PCENR   (*(volatile uint32_t *)0x4002101C)
#define RCC_APB2PCENR   (*(volatile uint32_t *)0x40021018)
#define RCC_CFGR0       (*(volatile uint32_t *)0x40021004)

#define GPIOA_CFGLR     (*(volatile uint32_t *)0x40010800)
#define GPIOA_OUTDR     (*(volatile uint32_t *)0x4001080C)

#define TIM2_CTLR1      (*(volatile uint32_t *)0x40000000)
#define TIM2_DMAINTENR  (*(volatile uint32_t *)0x4000000C)
#define TIM2_INTFR      (*(volatile uint32_t *)0x40000010)
#define TIM2_CHCTLR1    (*(volatile uint32_t *)0x40000018)
#define TIM2_CCER       (*(volatile uint32_t *)0x40000020)
#define TIM2_CNT        (*(volatile uint32_t *)0x40000024)
#define TIM2_PSC        (*(volatile uint32_t *)0x40000028)
#define TIM2_ATRLR      (*(volatile uint32_t *)0x4000002C)
#define TIM2_CH1CVR     (*(volatile uint32_t *)0x40000034)

#define TIMER_TICK_HZ           1000000UL  /* 1 tick = 1 microsecond */
#define TIMER_OVERFLOW_TICKS    65536UL
#define TIMEOUT_TICKS           5000000UL  /* 5 seconds without a pulse */
#define MIN_EDGE_INTERVAL_TICKS 2000UL     /* ignore edges closer than 2 ms */

/*
 * Existing wheel calibration retained from the project:
 * circumference = 1277 mm, two magnet/strip events per revolution.
 * speed(km/h) = frequency(Hz) * 2.2986
 */
#define WHEEL_CIRCUMFERENCE_MM 1277UL
#define PULSES_PER_REV          2UL

static volatile uint32_t timer_overflows = 0;
static volatile uint32_t previous_timestamp = 0;
static volatile uint32_t last_capture_timestamp = 0;
static volatile uint32_t pulse_count = 0;

static volatile uint32_t frequency_hz = 0;
static volatile uint32_t rpm = 0;
static volatile uint8_t speed_kmh = 0;
static volatile uint8_t have_previous_capture = 0;

/* Convert HCLK to the TIM2 input clock using the APB1 prescaler. */
static uint32_t Get_TIM2_Clock_Hz(void)
{
    uint32_t hclk = FUNCONF_SYSTEM_CORE_CLOCK;
    uint32_t ppre1 = (RCC_CFGR0 >> 8) & 0x7U;
    uint32_t apb1_div;

    if (ppre1 < 4U)
        apb1_div = 1U;
    else
        apb1_div = 1UL << (ppre1 - 3U); /* encodings 100..111 => /2,/4,/8,/16 */

    uint32_t pclk1 = hclk / apb1_div;

    /* Timer clock doubles when APB prescaler is not 1. */
    return (apb1_div == 1U) ? pclk1 : (pclk1 * 2U);
}

static void Clear_Speed_Values(void)
{
    frequency_hz = 0;
    rpm = 0;
    speed_kmh = 0;
}

/*
 * Build a 32-bit microsecond timestamp from the 16-bit capture and
 * the software overflow count. This ISR handles simultaneous UIF+CC1IF:
 * if CCR is in the lower half, capture happened after the overflow;
 * otherwise it happened before the overflow.
 */
void TIM2_IRQHandler(void) __attribute__((interrupt));
void TIM2_IRQHandler(void)
{
    uint32_t flags = TIM2_INTFR;

    if (flags & (1U << 0)) /* UIF: timer overflow */
    {
        timer_overflows++;
        TIM2_INTFR &= ~(1U << 0);
    }

    if (flags & (1U << 1)) /* CC1IF: PA0 edge captured */
    {
        uint32_t captured = TIM2_CH1CVR & 0xFFFFU;
        uint32_t high = timer_overflows;

        /*
         * timer_overflows has already been incremented above if UIF was
         * pending. A high CCR means the capture was just BEFORE that wrap,
         * so use the previous high word. A low CCR belongs AFTER the wrap.
         */
        if ((flags & (1U << 0)) && (captured >= 0x8000U))
            high--;

        uint32_t timestamp = (high << 16) | captured;

        pulse_count++;

        if (!have_previous_capture)
        {
            previous_timestamp = timestamp;
            last_capture_timestamp = timestamp;
            have_previous_capture = 1U;
        }
        else
        {
            uint32_t elapsed = timestamp - previous_timestamp;

            /* Debounce/noise rejection. */
            if (elapsed >= MIN_EDGE_INTERVAL_TICKS)
            {
                previous_timestamp = timestamp;
                last_capture_timestamp = timestamp;

                if (elapsed != 0U)
                {
                    /* Rounded integer frequency in Hz. */
                    frequency_hz = (TIMER_TICK_HZ + (elapsed / 2U)) / elapsed;

                    /* RPM = pulses/sec * 60 / pulses per revolution. */
                    rpm = ((uint64_t)TIMER_TICK_HZ * 60ULL +
                           ((uint64_t)elapsed * PULSES_PER_REV) / 2ULL) /
                          ((uint64_t)elapsed * PULSES_PER_REV);

                    /*
                     * km/h = frequency * circumference(mm) * 3.6
                     *        / (1000 * pulses/rev)
                     * Rounded to nearest whole km/h.
                     */
                    uint64_t numerator =
                        (uint64_t)TIMER_TICK_HZ *
                        WHEEL_CIRCUMFERENCE_MM * 36ULL;
                    uint64_t denominator =
                        (uint64_t)elapsed * PULSES_PER_REV * 10000ULL;

                    uint64_t calculated_speed =
                        (numerator + denominator / 2ULL) / denominator;

                    if (calculated_speed > 255ULL)
                        calculated_speed = 255ULL;

                    speed_kmh = (uint8_t)calculated_speed;
                }
            }
        }

        TIM2_INTFR &= ~(1U << 1);
    }
}

/*
 * Call regularly from main (the VD main loop already runs every 1 ms).
 * Speed is cleared only after 5 seconds without a valid new pulse.
 */
void Speed_Service(void)
{
    uint32_t overflows_snapshot = timer_overflows;
    uint32_t count_snapshot = TIM2_CNT & 0xFFFFU;
    uint32_t now = (overflows_snapshot << 16) | count_snapshot;
    uint32_t last = last_capture_timestamp;

    if (have_previous_capture && ((uint32_t)(now - last) >= TIMEOUT_TICKS))
    {
        Clear_Speed_Values();
        have_previous_capture = 0U; /* next pulse starts a fresh measurement */
    }
}

void Speed_Init(void)
{
    RCC_APB1PCENR |= (1U << 0); /* TIM2 clock */
    RCC_APB2PCENR |= (1U << 2); /* GPIOA clock */

    /*
     * PA0 input pull-up/down mode, select pull-up by setting ODR high.
     * Keep the external 4.7k-10k pull-up to 3.3 V as the preferred
     * electrical solution for the A3144 open-collector output.
     */
    GPIOA_CFGLR &= ~(0xFU << 0);
    GPIOA_CFGLR |=  (0x8U << 0);
    GPIOA_OUTDR |=  (1U << 0);

    uint32_t timer_clock = Get_TIM2_Clock_Hz();
    uint32_t prescaler = (timer_clock / TIMER_TICK_HZ);

    if (prescaler == 0U)
        prescaler = 1U;

    TIM2_CTLR1 = 0U;
    TIM2_PSC = prescaler - 1U;
    TIM2_ATRLR = 0xFFFFU;
    TIM2_CNT = 0U;

    /* CH1 mapped to TI1 (PA0), direct input. */
    TIM2_CHCTLR1 &= ~((3U << 0) | (15U << 4));
    TIM2_CHCTLR1 |= (1U << 0);

    /* Falling-edge capture, enable channel 1. */
    TIM2_CCER &= ~((1U << 0) | (1U << 1));
    TIM2_CCER |= (1U << 0) | (1U << 1);

    /* Clear pending flags, enable capture + update interrupts. */
    TIM2_INTFR = 0U;
    TIM2_DMAINTENR |= (1U << 1) | (1U << 0);

    timer_overflows = 0U;
    previous_timestamp = 0U;
    last_capture_timestamp = 0U;
    pulse_count = 0U;
    have_previous_capture = 0U;
    Clear_Speed_Values();

    NVIC_EnableIRQ(TIM2_IRQn);
    TIM2_CTLR1 |= 1U;
}

uint8_t Speed_getSpeed(void)
{
    return speed_kmh;
}

uint32_t Speed_getRPM(void)
{
    return rpm;
}

uint32_t Speed_getFrequency(void)
{
    return frequency_hz;
}

/* Diagnostic: increases on every detected falling edge, including the first. */
uint32_t Speed_getPulseCount(void)
{
    return pulse_count;
}

void Speed_Reset(void)
{
    previous_timestamp = 0U;
    last_capture_timestamp = 0U;
    pulse_count = 0U;
    timer_overflows = 0U;
    have_previous_capture = 0U;
    Clear_Speed_Values();
    TIM2_CNT = 0U;
}
