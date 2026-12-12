/**
 ******************************************************************************
 * @file    joint_est.c
 * @brief   Stage-1 estimator for joints 2 and 3, from the radio (M7).
 *          See joint_est.h.
 ******************************************************************************
 */
#include "joint_est.h"
#include "state_est.h"          /* STATE_EST_LPF_HZ, STATE_EST_RATE_HZ */
#include "shared_state.h"
#include "joint_radio_proto.h"
#include <math.h>

#ifdef JOINT_EST_HOST_TEST
/* PC unit test (tools/joint_link_sim/m7_joint_est_test.c) supplies these. */
uint32_t SharedClock_Us(void);
void     SharedClock_Start(void);
#define __disable_irq() ((void)0)
#define __enable_irq()  ((void)0)
#define __DMB()         __sync_synchronize()
#else
#include "main.h"
#include "shared_clock.h"
#endif

#define PI_F        3.14159265358979323846f
#define TWO_PI_F    6.28318530717958647692f
#define LSB_RAD     (TWO_PI_F / (float)JR_COUNTS_PER_REV)

static const float kSign[2] = { JOINT_EST_SIGN_2, JOINT_EST_SIGN_3 };

/* ---- Module state (control ISR unless noted) ---------------------------- */
static joint_est_t s_est;
static uint32_t    s_tail;            /* ring read index (M7-local) */
static bool        s_have_any;        /* a sample has been consumed */

static struct {
    float    off;                     /* raw angle at straight (ZeroStraight) */
    float    raw_rad;                 /* latest good raw angle */
    bool     have_raw;
    bool     have_prev;
    float    phi_prev;
    uint32_t t_prev;                  /* shared-clock time of phi_prev */
    uint32_t t_good;                  /* time of the newest good sample */
    bool     good;                    /* newest sample of this joint was good */
    float    vx1, vx2, vy1, vy2;      /* Butterworth delay line (JOINT_EST_KF 0) */
    float    x0, x1;                  /* Kalman state: angle, rate (JOINT_EST_KF 1) */
    float    p00, p01, p11;           /* Kalman covariance */
} s_j[2];

static float s_b0, s_b1, s_b2, s_a1, s_a2;

static inline float wrap_pi(float a)
{
    while (a >  PI_F) a -= TWO_PI_F;
    while (a <= -PI_F) a += TWO_PI_F;
    return a;
}

static void filter_reset(int j)
{
    s_j[j].vx1 = s_j[j].vx2 = s_j[j].vy1 = s_j[j].vy2 = 0.0f;
    s_j[j].x1 = 0.0f;
    s_j[j].have_prev = false;
    s_est.phi_dot[j] = 0.0f;
}

void JointEst_Init(void)
{
    /* Same biquad as state_est.c: Butterworth at STATE_EST_LPF_HZ, nominal
     * 1 kHz samples (the node's timer). */
    const float K = tanf(PI_F * STATE_EST_LPF_HZ / STATE_EST_RATE_HZ);
    const float Q = 0.70710678f;
    const float n = 1.0f / (1.0f + K / Q + K * K);
    s_b0 = K * K * n;
    s_b1 = 2.0f * s_b0;
    s_b2 = s_b0;
    s_a1 = 2.0f * (K * K - 1.0f) * n;
    s_a2 = (1.0f - K / Q + K * K) * n;

    for (int j = 0; j < 2; j++) {
        s_j[j].off = 0.0f;
        s_j[j].have_raw = false;
        s_j[j].good = false;
        filter_reset(j);
    }
    s_have_any = false;
    SharedClock_Start();              /* idempotent; the M4 starts it too */
    s_tail = g_shared.joint_head;     /* skip anything from before boot */
}

/* One sample for one joint. */
static void take(int j, uint16_t raw, uint32_t t)
{
    if (raw & JR_RAW_BAD) {           /* keep the last good estimate */
        s_j[j].good = false;
        return;
    }
    float a = (float)(raw & JR_RAW_MASK) * LSB_RAD;
    s_j[j].raw_rad = a;
    s_j[j].have_raw = true;
    float phi = wrap_pi(kSign[j] * (a - s_j[j].off));

#if JOINT_EST_KF
    /* Constant-velocity Kalman filter, stepped over each sample's own dt:
     * the state lives at the newest sample's time. */
    if (!s_j[j].have_prev || (t - s_j[j].t_prev) > JOINT_EST_MAX_GAP_US) {
        s_j[j].x0  = phi;                       /* (re)start from this sample */
        s_j[j].x1  = 0.0f;
        s_j[j].p00 = JOINT_EST_KF_R;
        s_j[j].p01 = 0.0f;
        s_j[j].p11 = JOINT_EST_KF_P0_RATE;
    } else {
        uint32_t dt_us = t - s_j[j].t_prev;
        if (dt_us == 0u) return;                /* same instant: nothing new */
        const float dt = (float)dt_us * 1e-6f;
        const float q  = JOINT_EST_KF_Q;
        /* predict */
        float x0  = s_j[j].x0 + s_j[j].x1 * dt;
        float p00 = s_j[j].p00 + dt * (2.0f * s_j[j].p01 + dt * s_j[j].p11)
                  + q * dt * dt * dt * (1.0f / 3.0f);
        float p01 = s_j[j].p01 + dt * s_j[j].p11 + q * dt * dt * 0.5f;
        float p11 = s_j[j].p11 + q * dt;
        /* update with this angle (innovation wrapped: the joint turns freely) */
        float y  = wrap_pi(phi - x0);
        float sv = 1.0f / (p00 + JOINT_EST_KF_R);
        float k0 = p00 * sv, k1 = p01 * sv;
        s_j[j].x0  = wrap_pi(x0 + k0 * y);
        s_j[j].x1  = s_j[j].x1 + k1 * y;
        s_j[j].p00 = (1.0f - k0) * p00;
        s_j[j].p01 = (1.0f - k0) * p01;
        s_j[j].p11 = p11 - k1 * p01;
    }
    s_j[j].have_prev = true;
    s_j[j].t_prev    = t;
    s_j[j].t_good    = t;
    s_j[j].good      = true;
    s_est.phi[j]     = s_j[j].x0;
    s_est.phi_dot[j] = s_j[j].x1;
    s_est.weak[j]    = (raw & JR_RAW_WEAK) != 0u;
    return;
#endif

    if (s_j[j].have_prev) {
        uint32_t dt_us = t - s_j[j].t_prev;
        if (dt_us == 0u) return;      /* same instant: nothing new */
        if (dt_us <= JOINT_EST_MAX_GAP_US) {
            float v_raw = wrap_pi(phi - s_j[j].phi_prev) / ((float)dt_us * 1e-6f);
            float v_f = s_b0 * v_raw + s_b1 * s_j[j].vx1 + s_b2 * s_j[j].vx2
                      - s_a1 * s_j[j].vy1 - s_a2 * s_j[j].vy2;
            s_j[j].vx2 = s_j[j].vx1;  s_j[j].vx1 = v_raw;
            s_j[j].vy2 = s_j[j].vy1;  s_j[j].vy1 = v_f;
            s_est.phi_dot[j] = v_f;
        } else {
            filter_reset(j);          /* long gap: rate unknown, start over */
        }
    }
    s_j[j].have_prev = true;
    s_j[j].phi_prev  = phi;
    s_j[j].t_prev    = t;
    s_j[j].t_good    = t;
    s_j[j].good      = true;
    s_est.phi[j]     = phi;
    s_est.weak[j]    = (raw & JR_RAW_WEAK) != 0u;
}

void JointEst_Tick(void)
{
    uint32_t h = g_shared.joint_head;
    __DMB();                          /* read entries only after the index */
    if (h - s_tail > JOINT_RING_LEN) {
        s_est.missed += h - s_tail - JOINT_RING_LEN;
        s_tail = h - JOINT_RING_LEN;
    }
    while (s_tail != h) {
        uint32_t k = s_tail++;
        uint32_t i = k % JOINT_RING_LEN;
        uint32_t t = g_shared.joint_ring[i].t_us;
        uint16_t r0 = g_shared.joint_ring[i].raw[0];
        uint16_t r1 = g_shared.joint_ring[i].raw[1];
        __DMB();
        if (g_shared.joint_head - k >= JOINT_RING_LEN) {
            s_est.missed++;           /* being overwritten while we read it */
            continue;
        }
        take(0, r0, t);
        take(1, r1, t);
        s_est.t_us = t;
        s_est.samples++;
        s_have_any = true;
    }

#if JOINT_EST_RADIO
    if (s_j[0].have_raw) g_shared.link_angle_rad[1] = s_j[0].raw_rad;
    if (s_j[1].have_raw) g_shared.link_angle_rad[2] = s_j[1].raw_rad;
#endif

    uint32_t now = SharedClock_Us();
    s_est.age_us = s_have_any ? now - s_est.t_us : 0u;
    g_shared.joint_age_us = (uint16_t)(s_est.age_us > 0xFFFFu ? 0xFFFFu : s_est.age_us);
    for (int j = 0; j < 2; j++) {
        uint32_t age = now - s_j[j].t_good;
        bool valid = s_j[j].good && (age < JOINT_EST_STALE_US);
        s_est.valid[j] = valid;
        if (valid) {
            uint32_t hold = (age < JOINT_EST_MAX_HOLD_US) ? age : JOINT_EST_MAX_HOLD_US;
            s_est.phi_now[j] = wrap_pi(s_est.phi[j] + s_est.phi_dot[j] * ((float)hold * 1e-6f));
        } else {
            s_est.phi_now[j] = s_est.phi[j];
        }
    }
    g_shared.joint_valid = (uint8_t)((s_est.valid[0] ? 1u : 0u) | (s_est.valid[1] ? 2u : 0u)
                                     | (s_est.zeroed ? 4u : 0u));
}

void JointEst_ZeroStraight(void)
{
    __disable_irq();
    for (int j = 0; j < 2; j++) {
        if (!s_j[j].have_raw) continue;
        s_j[j].off = s_j[j].raw_rad;
        filter_reset(j);              /* a step in phi must not shock phi_dot */
        s_est.phi[j] = 0.0f;
    }
    s_est.zeroed = s_j[0].have_raw && s_j[1].have_raw;
    __enable_irq();
}

void JointEst_Get(joint_est_t *out)
{
    __disable_irq();
    *out = s_est;
    __enable_irq();
}
