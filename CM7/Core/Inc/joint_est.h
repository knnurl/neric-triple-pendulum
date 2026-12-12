/**
 ******************************************************************************
 * @file    joint_est.h
 * @brief   Stage-1 estimator for joints 2 and 3, from the radio (M7).
 *
 *  Joints 2 and 3 are read by AS5047Ps on link 2 and arrive over the radio
 *  (XIAO ESP32C3 -> display ESP32 -> USART2 -> M4 joint_link.c) as timed
 *  samples in g_shared.joint_ring[]. Each carries the shared-clock time
 *  (TIM5, shared_clock.h) at which the node took it.
 *
 *  Per joint j (0 = joint 2, 1 = joint 3), on the 1 kHz estimator tick:
 *    phi[j]      joint angle, rad, 0 = straight, (-pi, +pi], at the newest
 *                good sample's time. These are JOINT angles, as measured:
 *                link 2 relative to link 1, link 3 relative to link 2.
 *    phi_dot[j]  rad/s: wrap-aware finite difference over the samples' own
 *                timestamps, smoothed by the same 2nd-order Butterworth as
 *                link 1 (STATE_EST_LPF_HZ)
 *    phi_now[j]  phi carried forward to this tick: phi + phi_dot * age. The
 *                age (radio path, typically 1 to 2 ms) is capped at
 *                JOINT_EST_MAX_HOLD_US.
 *
 *  Straight zero: captured together with link 1's upright zero (GUI
 *  "Zero θ" -> StateEst_ZeroUpright + JointEst_ZeroStraight), so hold the
 *  whole chain straight up when pressing it. RAM only.
 *
 *  valid[j]: the joint's newest sample is good (no JR_RAW_BAD) and younger
 *  than JOINT_EST_STALE_US. Nothing acts on it yet. A controller that uses
 *  joints 2 and 3 must make its controlled cart stop when either goes
 *  invalid (the 10 ms rule on the joint page).
 *
 *  Telemetry: with JOINT_EST_RADIO the control loop writes only
 *  g_shared.link_angle_rad[0] from SPI, and this module writes [1] and [2]
 *  with the raw radio angles (rad, unzeroed, like link 1's raw angle).
 *
 *  Contexts: JointEst_Tick runs in the TIM7 control-loop ISR (1 kHz tick).
 *  JointEst_ZeroStraight runs in main-loop context and briefly masks IRQs.
 ******************************************************************************
 */
#ifndef JOINT_EST_H
#define JOINT_EST_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Joints 2 and 3 come over the radio. The SPI chip selects for "encoders 2
 * and 3" in as5047p.h are placeholders on encoder 1's pin, so their angles
 * only ever repeated link 1's. */
#define JOINT_EST_RADIO         1

/* Sign per joint: +1 if a positive AS5047P angle change means the outer link
 * tips toward the rail's FAR end (+x) relative to the inner one. CHECK ON
 * BENCH, like STATE_EST_THETA_SIGN. */
#define JOINT_EST_SIGN_2        (+1.0f)
#define JOINT_EST_SIGN_3        (+1.0f)

#define JOINT_EST_STALE_US      10000u  /* older newest sample: not valid */
#define JOINT_EST_MAX_HOLD_US   5000u   /* never carry forward further */
#define JOINT_EST_MAX_GAP_US    20000u  /* longer gap between good samples:
                                           restart the rate filter */

typedef struct {
    float    phi[2];        /* rad, 0 = straight, at the sample time */
    float    phi_dot[2];    /* rad/s, filtered */
    float    phi_now[2];    /* rad, carried forward to the last tick */
    bool     valid[2];      /* good and fresh */
    bool     weak[2];       /* newest sample flagged MAGH/MAGL */
    bool     zeroed;        /* straight offsets captured this boot */
    uint32_t t_us;          /* shared-clock time of the newest sample */
    uint32_t age_us;        /* tick time - t_us at the last tick */
    uint32_t samples;       /* samples consumed since boot */
    uint32_t missed;        /* overwritten in the ring before the M7 read them */
} joint_est_t;

/* Filter coefficients, shared clock, ring read index. Call once from
 * USER CODE 2, after MX_TIM7_Init (shared_clock.h copies TIM7's prescaler). */
void JointEst_Init(void);

/* Consume new ring samples and update the estimate. Call from the control
 * loop ISR on each 1 kHz estimator tick, after StateEst_Tick. */
void JointEst_Tick(void);

/* Capture the straight zero of both joints (main-loop context). Does
 * nothing for a joint with no good sample yet. */
void JointEst_ZeroStraight(void);

/* Snapshot the latest estimate (masks the control ISR briefly). */
void JointEst_Get(joint_est_t *out);

#ifdef __cplusplus
}
#endif

#endif /* JOINT_EST_H */
