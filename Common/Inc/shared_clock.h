/**
 ******************************************************************************
 * @file    shared_clock.h
 * @brief   A 1 MHz, 32-bit free-running microsecond clock both cores read.
 *
 * TIM5 counts microseconds and wraps every 71.6 minutes; compare times with
 * unsigned subtraction. Either core may call SharedClock_Start(): it does
 * nothing if TIM5 already runs. Today the M4 starts it (esp_link.c) to stamp
 * the joints 2 + 3 samples; the M7 can read the same counter to place them on
 * its own timeline.
 *
 * Prescaler: TIM5 and TIM7 are both APB1 timers on the same kernel clock, and
 * the M7 sets TIM7 to a 1 MHz tick (PSC 199, ARR 199 for the 5 kHz loop), so
 * TIM5 copies TIM7's prescaler. Call it only after the M7 has configured
 * TIM7: the M4 waits for m7_ready before starting its tasks, so that holds.
 ******************************************************************************
 */
#ifndef SHARED_CLOCK_H
#define SHARED_CLOCK_H

#include <stdint.h>
#include "stm32h7xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

static inline void SharedClock_Start(void)
{
    if (TIM5->CR1 & TIM_CR1_CEN) return;          /* already running */
    __HAL_RCC_TIM5_CLK_ENABLE();
    TIM5->CR1 = 0u;
    TIM5->PSC = TIM7->PSC;                        /* 1 MHz, see above */
    TIM5->ARR = 0xFFFFFFFFu;
    TIM5->CNT = 0u;
    TIM5->EGR = TIM_EGR_UG;                       /* load PSC now */
    TIM5->SR  = 0u;
    TIM5->CR1 = TIM_CR1_CEN;
}

/* Microseconds, free-running, wraps at 2^32. */
static inline uint32_t SharedClock_Us(void)
{
    return TIM5->CNT;
}

#ifdef __cplusplus
}
#endif

#endif /* SHARED_CLOCK_H */
