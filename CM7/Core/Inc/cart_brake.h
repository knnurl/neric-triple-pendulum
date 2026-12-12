/**
 ******************************************************************************
 * @file    cart_brake.h
 * @brief   Controlled cart stop from cart states only (M7).
 *
 *  When a run must end with the cart moving, the default is still to cut
 *  torque and coast (a freewheeling cart is kinder to a falling pendulum).
 *  The brake instead keeps the axis in closed loop and pushes against the
 *  cart's velocity until it stops; the caller then idles the axis:
 *
 *      u = -u_max * clamp(x_dot / CART_BRAKE_SAT_REVS, -1, +1)
 *
 *  with u_max the controller's own output clamp (BAL_U_MAX, SWING_U_MAX),
 *  so it works on the torque and the accel input paths alike. It ends when
 *  |x_dot| < CART_BRAKE_STOP_REVS for CART_BRAKE_STILL_MS, or after
 *  CART_BRAKE_MAX_MS. It needs only x_dot: callers coast instead whenever the
 *  ODrive's estimate stream is stale or the axis has faulted.
 *
 *  Where it is used (balance_ctrl.c, swingup_ctrl.c):
 *    - CTRL_USES_JOINTS_23 = 1 (a controller that uses joints 2 + 3): joint
 *      loss (either joint invalid, joint_est.h) ends the run with the brake.
 *      The joint page's rule: no radio sample for 10 ms -> controlled stop.
 *    - CART_BRAKE_ON_ABORT = 1: every abort that still has cart states
 *      brakes instead of coasting.
 *  Both ship 0: behaviour today is unchanged. Turn the first on with the
 *  triple controller, the second for fast runs where coasting could reach
 *  the end stops hard (the stops are sized for about 1 m/s).
 *
 *  Pure: no HAL, unit-tested on the PC (tools/joint_link_sim/m7_cart_brake_test.c).
 ******************************************************************************
 */
#ifndef CART_BRAKE_H
#define CART_BRAKE_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef CTRL_USES_JOINTS_23
#define CTRL_USES_JOINTS_23     0
#endif
#ifndef CART_BRAKE_ON_ABORT
#define CART_BRAKE_ON_ABORT     0
#endif

#define CART_BRAKE_SAT_REVS     1.0f    /* full brake above this |x_dot|, rev/s */
#define CART_BRAKE_STOP_REVS    0.2f    /* "stopped" below this, rev/s */
#define CART_BRAKE_STILL_MS     20u     /* ... for this long */
#define CART_BRAKE_MAX_MS       500u    /* give up and coast after this */

typedef struct {
    uint32_t ms;          /* 1 ms steps since Begin */
    uint32_t still_ms;    /* consecutive steps below CART_BRAKE_STOP_REVS */
} cart_brake_t;

void  CartBrake_Begin(cart_brake_t *b);

/* One 1 ms step. x_dot: cart velocity, rev/s. u_max: the output clamp.
 * Returns the command; *done = true (and 0) when the cart has stopped or
 * the time is up, after which the caller idles the axis. */
float CartBrake_Step(cart_brake_t *b, float x_dot, float u_max, bool *done);

#ifdef __cplusplus
}
#endif

#endif /* CART_BRAKE_H */
