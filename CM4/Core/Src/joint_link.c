/**
 ******************************************************************************
 * @file    joint_link.c
 * @brief   Joints 2 + 3 from the display into g_shared.joint_ring[]. See
 *          joint_link.h for the timing model.
 ******************************************************************************
 */
#include "joint_link.h"
#include "joint_radio_proto.h"
#include "esp_link_proto.h"
#include "shared_state.h"
#include <string.h>

#ifdef JOINT_LINK_HOST_TEST
#define __DMB() __sync_synchronize()
#else
#include "stm32h7xx.h"
#endif

static uint32_t s_last_idx = 0u;
static uint8_t  s_have = 0u;

void JointLink_Reset(void)
{
    s_have = 0u;
}

static void publish(uint32_t idx, uint32_t t_us, const JrSample_t *s, const JrPacket_t *p)
{
    uint32_t h = g_shared.joint_head;
    uint32_t i = h % JOINT_RING_LEN;
    g_shared.joint_ring[i].idx     = idx;
    g_shared.joint_ring[i].t_us    = t_us;
    g_shared.joint_ring[i].raw[0]  = s->raw[0];
    g_shared.joint_ring[i].raw[1]  = s->raw[1];
    g_shared.joint_ring[i].diag[0] = p->diag[0];
    g_shared.joint_ring[i].diag[1] = p->diag[1];
    g_shared.joint_ring[i].agc[0]  = p->agc[0];
    g_shared.joint_ring[i].agc[1]  = p->agc[1];
    __DMB();                         /* entry before the index that publishes it */
    g_shared.joint_head = h + 1u;
}

int JointLink_OnFrame(const uint8_t *payload, uint8_t len, uint32_t t_end_us,
                      uint32_t frame_us)
{
    JrForward_t f;
    if (len != sizeof(f)) {
        g_shared.joint_bad++;
        return -1;
    }
    memcpy(&f, payload, sizeof(f));
    if (f.pkt.magic != JR_MAGIC || f.pkt.version != JR_VERSION) {
        g_shared.joint_bad++;
        return -1;
    }
    g_shared.joint_frames++;
    g_shared.joint_rssi = f.rssi_dbm;

    /* When the node handed this packet to its radio, on the shared clock. */
    uint32_t t_send = t_end_us - frame_us - f.fwd_us - JOINT_RADIO_LATENCY_US;

    uint32_t seq = f.pkt.seq;
    uint32_t n_new = 1u;                  /* first packet: just its newest sample */
    if (s_have) {
        int32_t d = (int32_t)(seq - s_last_idx);
        if (d <= 0 && d >= -JOINT_STALE_WINDOW) {
            return 0;                     /* duplicate or late copy: nothing new */
        }
        if (d < 0) {
            g_shared.joint_restarts++;    /* node restarted: start over */
        } else {
            n_new = (uint32_t)d;
            if (n_new > JR_NSAMP) {
                g_shared.joint_lost += n_new - JR_NSAMP;
                n_new = JR_NSAMP;
            }
        }
    }

    /* Publish the new samples oldest first; s[k] is sample seq - k. */
    int published = 0;
    for (uint32_t k = n_new; k-- > 0u; ) {
        const JrSample_t *s = &f.pkt.s[k];
        if (s->age_us == 0xFFFFu) continue;   /* node had not taken it yet */
        publish(seq - k, t_send - s->age_us, s, &f.pkt);
        published++;
    }
    s_last_idx = seq;
    s_have = 1u;
    return published;
}
