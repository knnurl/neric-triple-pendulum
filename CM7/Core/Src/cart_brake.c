/**
 ******************************************************************************
 * @file    cart_brake.c
 * @brief   Controlled cart stop from cart states only. See cart_brake.h.
 ******************************************************************************
 */
#include "cart_brake.h"
#include <math.h>

void CartBrake_Begin(cart_brake_t *b)
{
    b->ms = 0u;
    b->still_ms = 0u;
}

float CartBrake_Step(cart_brake_t *b, float x_dot, float u_max, bool *done)
{
    b->ms++;
    b->still_ms = (fabsf(x_dot) < CART_BRAKE_STOP_REVS) ? b->still_ms + 1u : 0u;
    if (b->still_ms >= CART_BRAKE_STILL_MS || b->ms >= CART_BRAKE_MAX_MS) {
        *done = true;
        return 0.0f;
    }
    *done = false;
    float r = x_dot / CART_BRAKE_SAT_REVS;
    if (r >  1.0f) r =  1.0f;
    if (r < -1.0f) r = -1.0f;
    return -u_max * r;
}
