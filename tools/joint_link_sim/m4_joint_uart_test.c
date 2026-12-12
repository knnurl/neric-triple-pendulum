/* m4_joint_uart_test.c: PC test of CM4/Core/Src/joint_uart_rx.c (the cart
 * receiver's UART parser) feeding the real joint_link.c. Built by run.sh.
 *
 * A 512-byte DMA ring at 2 Mbaud (5 us per byte), filled the way the DMA
 * would, wrapping several times. 30 joint frames at 1 kHz, junk bytes
 * between some, one frame with a bad CRC (its sample must come back from
 * the next frame's repeat), and one frame of another type. RX events are
 * an idle event after each burst (one byte of silence later) and a
 * transfer-complete event whenever the ring wraps, as on the chip.
 *
 * The node takes sample k at T0 + 1000k us and sends 40 us later; the frame
 * ends 300 (radio, = JOINT_RADIO_LATENCY_US) + 100 (forward) + 215 (UART) us
 * after that. So every published sample time must come back as exactly
 * T0 + 1000k. */
#include <stdio.h>
#include <string.h>
#include "joint_radio_proto.h"
#include "esp_link_proto.h"
#include "joint_link.h"
#include "joint_uart_rx.h"
#include "shared_state.h"

SharedState_t g_shared;
static int g_fail = 0;
#define CHECK(cond, ...) do { if (!(cond)) { g_fail++; printf("FAIL line %d: ", __LINE__); \
                              printf(__VA_ARGS__); printf("\n"); } } while (0)

#define RING   512u
#define BYTE_US 5u
#define T0     1000000u
static uint8_t  ring[RING];
static uint16_t head = 0, tail = 0;

static void ring_put(const uint8_t *b, unsigned n, uint32_t *t)
{
    for (unsigned i = 0; i < n; i++) {
        ring[head] = b[i];
        *t += BYTE_US;                                  /* this byte ends now */
        head = (uint16_t)((head + 1u) % RING);
        if (head == 0) {                                /* DMA transfer complete */
            JointUartRx_Drain(ring, RING, &tail, head, *t, BYTE_US * 1000u, 215u);
        }
    }
}

static unsigned frame(uint8_t *out, uint8_t type, const void *payload, uint8_t len)
{
    out[0] = ESPLINK_SYNC0; out[1] = ESPLINK_SYNC1; out[2] = type; out[3] = len;
    memcpy(out + 4, payload, len);
    uint8_t tmp[2 + 64]; tmp[0] = type; tmp[1] = len; memcpy(tmp + 2, payload, len);
    out[4 + len] = esplink_crc8(tmp, 2u + len);
    return 5u + len;
}

int main(void)
{
    memset(&g_shared, 0, sizeof(g_shared));
    JointLink_Reset();
    JointUartRx_Reset();
    CHECK(JOINT_FRAME_US(JR_CART_UART_BAUD) == 215u, "frame time %u", (unsigned)JOINT_FRAME_US(JR_CART_UART_BAUD));

    const uint32_t first = 100, n = 30, bad = 120;
    for (uint32_t k = first; k < first + n; k++) {
        JrForward_t f;
        memset(&f, 0, sizeof(f));
        f.pkt.magic = JR_MAGIC; f.pkt.version = JR_VERSION; f.pkt.seq = k;
        for (uint32_t i = 0; i < JR_NSAMP; i++) {
            f.pkt.s[i].age_us = (uint16_t)(1000u * i + 40u);
            f.pkt.s[i].raw[0] = (uint16_t)(k - i);
            f.pkt.s[i].raw[1] = (uint16_t)(k - i + 5u);
        }
        f.fwd_us = 100; f.rssi_dbm = -40;

        uint8_t buf[64];
        unsigned len = frame(buf, ESPLINK_TYPE_JOINTS, &f, sizeof(f));
        if (k == bad) buf[10] ^= 0x01;                  /* corrupt it: CRC fails */
        uint32_t end   = T0 + 1000u * k + 40u + 300u + 100u + 215u;
        uint32_t t     = end - (uint32_t)len * BYTE_US; /* start of the burst */

        if (k % 7 == 3) {                               /* junk before the frame */
            static const uint8_t junk[] = { 0x00, 0x13, 0xFF, 0x55, 0x7E, 0x00 };
            uint32_t tj = t - 50u;
            ring_put(junk, sizeof(junk), &tj);
        }
        if (k == 111) {                                 /* a SET_MODE in front of it */
            uint8_t m = 0, other[8];
            unsigned ol = frame(other, ESPLINK_TYPE_SET_MODE, &m, 1);
            uint32_t to = t - 100u;
            ring_put(other, ol, &to);
        }
        ring_put(buf, len, &t);
        CHECK(t == end, "burst timing");
        /* idle event: one byte of silence after the burst */
        JointUartRx_Drain(ring, RING, &tail, head, (t + BYTE_US) - BYTE_US, BYTE_US * 1000u, 215u);
    }

    const joint_uart_stats_t *st = JointUartRx_Stats();
    printf("parser: %u joint frames, %u bad CRC, %u length errors, %u other frames\n",
           (unsigned)st->frames, (unsigned)st->crc_err, (unsigned)st->len_err, (unsigned)st->other);
    printf("joint_link: %u frames accepted, %u samples published, %u lost\n",
           (unsigned)g_shared.joint_frames, (unsigned)g_shared.joint_head, (unsigned)g_shared.joint_lost);
    CHECK(st->frames == n - 1 && st->crc_err == 1 && st->other == 1 && st->len_err == 0, "parser counts");
    CHECK(g_shared.joint_head == n, "all %u samples published once, got %u", (unsigned)n, (unsigned)g_shared.joint_head);
    CHECK(g_shared.joint_lost == 0, "the bad frame's sample came back from the repeat");

    int exact = 0;
    for (uint32_t j = 0; j < JOINT_RING_LEN; j++) {
        uint32_t e = (g_shared.joint_head - JOINT_RING_LEN + j) % JOINT_RING_LEN;
        uint32_t idx = g_shared.joint_ring[e].idx;
        uint32_t want = T0 + 1000u * idx;
        CHECK(idx == first + n - JOINT_RING_LEN + j, "order: %u", (unsigned)idx);
        CHECK(g_shared.joint_ring[e].t_us == want, "sample %u time %u, want %u%s", (unsigned)idx,
              (unsigned)g_shared.joint_ring[e].t_us, (unsigned)want, idx == bad ? " (recovered)" : "");
        CHECK(g_shared.joint_ring[e].raw[0] == (uint16_t)idx, "sample %u raw", (unsigned)idx);
        exact += g_shared.joint_ring[e].t_us == want;
    }
    printf("last %u samples, including #%u recovered from a repeat: %d exact to the microsecond\n",
           (unsigned)JOINT_RING_LEN, (unsigned)bad, exact);
    printf("m4_joint_uart_test: %s (%d failed)\n", g_fail ? "FAIL" : "PASS", g_fail);
    return g_fail ? 1 : 0;
}
