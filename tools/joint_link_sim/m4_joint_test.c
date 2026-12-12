/* m4_joint_test.c: PC unit test for CM4/Core/Src/joint_link.c, the M4 handler
 * for esp_link frame 0x30 (joints 2 + 3). Built and run by run.sh.
 *
 * Checks: the sample-time arithmetic, recovering samples from the repeats,
 * counting the ones that are gone, ignoring duplicates and late copies, node
 * restarts, rejected frames, the ring wrap, and skipping samples the node had
 * not taken yet. */
#include <stdio.h>
#include <string.h>
#include "joint_radio_proto.h"
#include "esp_link_proto.h"
#include "joint_link.h"
#include "shared_state.h"

SharedState_t g_shared;
static int g_fail = 0;

#define CHECK(cond, ...) do { if (!(cond)) { g_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); \
                              printf(__VA_ARGS__); printf("\n"); } } while (0)

static const uint32_t kFwd = 200, kFrameUs = JOINT_FRAME_US(921600u);   /* 467 us */

/* A frame for sample seq: s[k] is sample seq - k, taken (1000*k + 40) us
 * before the send; raw angle = the sample index, for checking. */
static int send(uint32_t seq, uint32_t t_end, uint8_t magic, int young_node)
{
    JrForward_t f;
    memset(&f, 0, sizeof(f));
    f.pkt.magic = magic;
    f.pkt.version = JR_VERSION;
    f.pkt.seq = seq;
    for (uint32_t k = 0; k < JR_NSAMP; k++) {
        f.pkt.s[k].age_us = (young_node && k > 0) ? 0xFFFFu : (uint16_t)(1000u * k + 40u);
        f.pkt.s[k].raw[0] = (uint16_t)((seq - k) & JR_RAW_MASK);
        f.pkt.s[k].raw[1] = (uint16_t)((seq - k + 7u) & JR_RAW_MASK);
    }
    f.pkt.diag[0] = JR_DIAG_LF;
    f.pkt.agc[1] = 71;
    f.fwd_us = (uint16_t)kFwd;
    return JointLink_OnFrame((const uint8_t *)&f, (uint8_t)sizeof(f), t_end, kFrameUs);
}

/* Newest n published samples, oldest first, must be idx0, idx0+1, ... */
static void expect_tail(uint32_t idx0, uint32_t n)
{
    uint32_t h = g_shared.joint_head;
    for (uint32_t j = 0; j < n; j++) {
        uint32_t e = (h - n + j) % JOINT_RING_LEN;
        CHECK(g_shared.joint_ring[e].idx == idx0 + j, "ring idx %u, want %u",
              (unsigned)g_shared.joint_ring[e].idx, (unsigned)(idx0 + j));
        CHECK(g_shared.joint_ring[e].raw[0] == ((idx0 + j) & JR_RAW_MASK), "raw does not match idx");
    }
}

static uint32_t t_of(uint32_t back) { return g_shared.joint_ring[(g_shared.joint_head - 1 - back) % JOINT_RING_LEN].t_us; }

int main(void)
{
    memset(&g_shared, 0, sizeof(g_shared));
    JointLink_Reset();

    /* 1. First frame: only its newest sample. t = end - 467 - fwd - latency - age. */
    CHECK(send(10, 1000000, JR_MAGIC, 0) == 1, "first frame publishes 1");
    expect_tail(10, 1);
    CHECK(t_of(0) == 1000000 - kFrameUs - kFwd - JOINT_RADIO_LATENCY_US - 40,
          "sample time %u", (unsigned)t_of(0));
    CHECK(g_shared.joint_ring[0].diag[0] == JR_DIAG_LF && g_shared.joint_ring[0].agc[1] == 71, "diag/agc copied");

    /* 2. Next frame. */
    CHECK(send(11, 1001000, JR_MAGIC, 0) == 1, "seq 11");
    expect_tail(10, 2);

    /* 3. Two packets lost (12, 13): frame 14 carries 12, 13, 14. Nothing lost. */
    CHECK(send(14, 1004000, JR_MAGIC, 0) == 3, "seq 14 recovers 12, 13");
    expect_tail(10, 5);
    CHECK(g_shared.joint_lost == 0, "nothing lost yet");
    CHECK(t_of(0) - t_of(1) == 1000 && t_of(1) - t_of(2) == 1000, "1 ms apart from ages");

    /* 4. Four packets lost (15..18): frame 19 carries 17, 18, 19. 15, 16 gone. */
    CHECK(send(19, 1009000, JR_MAGIC, 0) == 3, "seq 19");
    expect_tail(17, 3);
    CHECK(g_shared.joint_lost == 2, "lost %u, want 2", (unsigned)g_shared.joint_lost);

    /* 5. Duplicate and late copy: nothing. */
    uint32_t h = g_shared.joint_head;
    CHECK(send(19, 1009100, JR_MAGIC, 0) == 0, "duplicate");
    CHECK(send(17, 1009200, JR_MAGIC, 0) == 0, "late copy");
    CHECK(g_shared.joint_head == h, "no new samples");

    /* 6. Bad frames. */
    CHECK(send(20, 1010000, 0x00, 0) == -1, "bad magic");
    {
        uint8_t junk[10] = {0};
        CHECK(JointLink_OnFrame(junk, sizeof(junk), 1, kFrameUs) == -1, "bad length");
    }
    CHECK(g_shared.joint_bad == 2, "bad %u, want 2", (unsigned)g_shared.joint_bad);

    /* 7. Node restart: sequence back to 0; its older samples not taken yet. */
    CHECK(send(0, 2000000, JR_MAGIC, 1) == 1, "restart publishes the newest");
    CHECK(g_shared.joint_restarts == 1, "restarts %u", (unsigned)g_shared.joint_restarts);
    expect_tail(0, 1);
    /* Two packets lost again, but s[1] and s[2] of frame 3 were never taken
     * (age 0xFFFF): only sample 3 is published, and nothing counts as lost. */
    CHECK(send(3, 2003000, JR_MAGIC, 1) == 1, "untaken samples skipped");
    CHECK(g_shared.joint_ring[(g_shared.joint_head - 1) % JOINT_RING_LEN].idx == 3 &&
          g_shared.joint_ring[(g_shared.joint_head - 2) % JOINT_RING_LEN].idx == 0, "0 then 3");
    CHECK(g_shared.joint_lost == 2, "still 2 lost");

    /* 8. Ring wrap: 40 more in-order frames; the last 16 are in order. */
    for (uint32_t s = 4; s < 44; s++) send(s, 2001000 + 1000 * s, JR_MAGIC, 0);
    expect_tail(44 - JOINT_RING_LEN, JOINT_RING_LEN);
    /* accepted: 10, 11, 14, 19, the duplicate and late copy, 0, 3, then 40 */
    CHECK(g_shared.joint_frames == 4 + 2 + 2 + 40, "frames %u", (unsigned)g_shared.joint_frames);

    /* 9. Shared clock wrap: times are unsigned, so they wrap cleanly. */
    send(44, 100, JR_MAGIC, 0);   /* t_end near zero: sample time wraps below 0 */
    CHECK(t_of(0) == (uint32_t)(100u - kFrameUs - kFwd - JOINT_RADIO_LATENCY_US - 40u), "wrap");

    printf("m4_joint_test: %s (%d failed)\n", g_fail ? "FAIL" : "PASS", g_fail);
    return g_fail ? 1 : 0;
}
