/* m7_joint_est_test.c: PC test of the STM32 side of joints 2 + 3, chaining
 * the real M4 handler (CM4/Core/Src/joint_link.c) into the real M7
 * estimator (CM7/Core/Src/joint_est.c) through g_shared.joint_ring[].
 * Built and run by run.sh.
 *
 * The node samples every 1 ms with +-40 us jitter. Each frame reaches the
 * M4 967 us after the send (467 us UART + 200 us forward + the radio
 * latency the M4 assumes), so sample times rebuild exactly and any error is
 * the estimator's. The M7 ticks at 1 kHz on its own phase. Motion:
 *   joint 2: 0.5 sin(2 pi 1.5 t) rad
 *   joint 3: 0.3 + 4 t rad, wrapping through +-pi every 1.6 s
 */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "joint_link.h"
#include "joint_est.h"
#include "joint_radio_proto.h"
#include "shared_state.h"

SharedState_t g_shared;
static uint32_t g_now;
uint32_t SharedClock_Us(void) { return g_now; }
void SharedClock_Start(void) {}

static int g_fail = 0;
#define CHECK(cond, ...) do { if (!(cond)) { g_fail++; printf("FAIL line %d: ", __LINE__); \
                              printf(__VA_ARGS__); printf("\n"); } } while (0)

#define PI 3.14159265358979323846
static double truth(int j, double t_s)
{
    if (j == 0) return 0.5 * sin(2 * PI * 1.5 * t_s);
    double a = fmod(0.3 + 4.0 * t_s + PI, 2 * PI);
    return (a < 0 ? a + 2 * PI : a) - PI;
}
static double truth_dot(int j, double t_s)
{
    return j == 0 ? 0.5 * 2 * PI * 1.5 * cos(2 * PI * 1.5 * t_s) : 4.0;
}
static double wrap(double a) { while (a > PI) a -= 2 * PI; while (a <= -PI) a += 2 * PI; return a; }
static uint16_t to_raw(double a)
{
    long c = lround(a / (2 * PI) * JR_COUNTS_PER_REV);
    return (uint16_t)(((c % 16384) + 16384) % 16384);
}

/* Node state: sample times of the last three samples. */
static uint32_t s_t[3];
static uint16_t s_raw[3][2];
static uint32_t s_seq = 0;
static int      s_bad3 = 0;      /* joint 3 sensor fault: samples flagged BAD */

static uint32_t jitter(uint32_t k) { return (uint32_t)((k * 2654435761u) % 81u); } /* 0..80 */

/* The node takes sample k at about k ms; sends 40 us later. Returns the
 * frame-end time at the M4. */
static uint32_t node_sample_and_frame(uint32_t k, JrForward_t *f)
{
    uint32_t ts = 1000000u + 1000u * k + jitter(k) - 40u;   /* sample time */
    for (int i = 2; i > 0; i--) { s_t[i] = s_t[i - 1]; s_raw[i][0] = s_raw[i - 1][0]; s_raw[i][1] = s_raw[i - 1][1]; }
    s_t[0] = ts;
    s_raw[0][0] = to_raw(truth(0, ts * 1e-6));
    s_raw[0][1] = (uint16_t)(to_raw(truth(1, ts * 1e-6)) | (s_bad3 ? JR_RAW_BAD : 0));
    uint32_t send = ts + 40u;
    memset(f, 0, sizeof(*f));
    f->pkt.magic = JR_MAGIC; f->pkt.version = JR_VERSION; f->pkt.seq = s_seq++;
    for (uint32_t i = 0; i < JR_NSAMP; i++) {
        f->pkt.s[i].age_us = (k >= i) ? (uint16_t)(send - s_t[i]) : 0xFFFFu;
        f->pkt.s[i].raw[0] = s_raw[i][0];
        f->pkt.s[i].raw[1] = s_raw[i][1];
    }
    f->fwd_us = 200;
    return send + 300u + 200u + 467u;
}

int main(void)
{
    memset(&g_shared, 0, sizeof(g_shared));
    JointLink_Reset();
    JointEst_Init();

    double err_now_max = 0, err_raw_max = 0, rate3_err_max = 0, phi_err_max = 0;
    double rate3_err_sum = 0, rate3_sq = 0, rate2_sq = 0; int rate3_n = 0;
    int was_invalid_in_gap = 0, valid_after_gap = 0, j3_invalid_while_bad = 0, j2_valid_while_bad = 0;
    uint32_t next_frame_k = 0, next_tick = 1000000u + 600u;
    JrForward_t f;
    uint32_t frame_t = node_sample_and_frame(0, &f);

    for (int step = 0; step < 4000; step++) {   /* 4 s */
        /* Next event: frame arrival or M7 tick, whichever is sooner. */
        int gap = (next_frame_k >= 2000 && next_frame_k < 2015);   /* radio silent 15 ms at t = 3 s */
        if (frame_t <= next_tick) {
            g_now = frame_t;
            if (!gap) JointLink_OnFrame((const uint8_t *)&f, sizeof(f), frame_t, 467u);
            next_frame_k++;
            s_bad3 = (next_frame_k >= 2500 && next_frame_k < 2505);
            frame_t = node_sample_and_frame(next_frame_k, &f);
            step--;
            continue;
        }
        g_now = next_tick;
        int stalled = (next_tick > 3700000u && next_tick < 3730000u);  /* M7 misses 30 ticks */
        if (!stalled) JointEst_Tick();
        next_tick += 1000u;
        if (stalled) continue;

        joint_est_t e;
        JointEst_Get(&e);
        double tn = g_now * 1e-6;
        if (g_now > 1200000u && g_now < 3000000u) {           /* settled, no faults */
            CHECK(e.valid[0] && e.valid[1], "valid at t=%.3f", tn);
            double et = e.t_us * 1e-6;
            phi_err_max   = fmax(phi_err_max, fabs(wrap(e.phi[0] - truth(0, et))));
            err_now_max   = fmax(err_now_max, fabs(wrap(e.phi_now[0] - truth(0, tn))));
            err_raw_max   = fmax(err_raw_max, fabs(wrap(e.phi[0] - truth(0, tn))));
            rate3_err_max = fmax(rate3_err_max, fabs(e.phi_dot[1] - 4.0));
            rate3_err_sum += e.phi_dot[1] - 4.0; rate3_n++;
            rate3_sq += (e.phi_dot[1] - 4.0) * (e.phi_dot[1] - 4.0);
            { double d = e.phi_dot[0] - truth_dot(0, et); rate2_sq += d * d; }
            CHECK(e.age_us > 900 && e.age_us < 3000, "age %u us", (unsigned)e.age_us);
        }
        if (g_now > 3013000u && g_now < 3015000u && !e.valid[0]) was_invalid_in_gap = 1;
        if (g_now > 3030000u && g_now < 3040000u && e.valid[0]) valid_after_gap = 1;
        if (g_now > 3502000u && g_now < 3505000u) {
            if (!e.valid[1]) j3_invalid_while_bad = 1;
            if (e.valid[0]) j2_valid_while_bad = 1;
        }
    }
    joint_est_t e;
    JointEst_Get(&e);

    printf("joint 2: phi vs truth at sample time  max %.5f rad (14-bit LSB %.5f)\n", phi_err_max, 2 * PI / 16384);
    printf("joint 2: phi_now vs truth now         max %.5f rad (uncompensated phi: %.5f)\n", err_now_max, err_raw_max);
    printf("joint 3: phi_dot vs 4 rad/s, through the +-pi wrap  mean error %+.5f, max %.4f rad/s\n",
           rate3_err_sum / rate3_n, rate3_err_max);
    printf("joint 2: phi_dot vs true rate (1.5 Hz swing)  rms error %.4f rad/s\n", sqrt(rate2_sq / rate3_n));
    printf("joint 3: phi_dot noise at constant rate         rms %.4f rad/s\n", sqrt(rate3_sq / rate3_n));
    printf("samples %u, missed in the ring %u  (filter: %s)\n", (unsigned)e.samples, (unsigned)e.missed,
           JOINT_EST_KF ? "Kalman" : "Butterworth");

    CHECK(phi_err_max < 0.0005, "phi tracks the sample");
    CHECK(err_now_max < 0.25 * err_raw_max && err_now_max < 0.002, "carry-forward removes the radio delay");
    /* 1 count in 1 ms is 0.38 rad/s before filtering, so some rate noise is
     * quantisation. A wrap bug would be thousands of rad/s, and a bias would
     * show in the mean. Limits hold for both filters at their defaults. */
    CHECK(rate3_err_max < 0.1, "rate through the wrap: peak %.4f", rate3_err_max);
    CHECK(sqrt(rate3_sq / rate3_n) < 0.03, "rate noise at steady speed");
    CHECK(fabs(rate3_err_sum / rate3_n) < 0.005, "rate through the wrap: no bias");
    CHECK(sqrt(rate2_sq / rate3_n) < 0.25, "rate on the swing");
    CHECK(was_invalid_in_gap, "invalid 10 ms into a radio gap");
    CHECK(valid_after_gap, "valid again after the gap");
    CHECK(j3_invalid_while_bad && j2_valid_while_bad, "a BAD joint 3 does not invalidate joint 2");
    CHECK(e.missed > 0, "M7 stall counted as missed samples");
    CHECK(fabs(g_shared.link_angle_rad[1] - fmod(truth(0, e.t_us * 1e-6) + 2 * PI, 2 * PI)) < 0.001,
          "link_angle_rad[1] carries the raw radio angle");

    /* Zero with the chain held "straight" now: phi reads ~0, then tracks the change. */
    double t0 = e.t_us * 1e-6;
    JointEst_ZeroStraight();
    for (int k = 0; k < 50; k++) {
        g_now = frame_t; JointLink_OnFrame((const uint8_t *)&f, sizeof(f), frame_t, 467u);
        next_frame_k++; frame_t = node_sample_and_frame(next_frame_k, &f);
        g_now += 300; JointEst_Tick();
    }
    JointEst_Get(&e);
    double expect = wrap(truth(0, e.t_us * 1e-6) - truth(0, t0));
    CHECK(e.zeroed, "zeroed");
    CHECK(fabs(wrap(e.phi[0] - expect)) < 0.002, "after zero: phi %.4f, expected %.4f", e.phi[0], expect);

    printf("m7_joint_est_test: %s (%d failed)\n", g_fail ? "FAIL" : "PASS", g_fail);
    return g_fail ? 1 : 0;
}
