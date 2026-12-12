/**
 ******************************************************************************
 * @file    joint_uart_rx.c
 * @brief   Byte-stream parser for the cart receiver's UART. See joint_uart_rx.h.
 ******************************************************************************
 */
#include "joint_uart_rx.h"
#include "esp_link_proto.h"
#include "joint_radio_proto.h"
#include "joint_link.h"

#ifdef JOINT_UART_HOST_TEST
#define JU_LOCK()   ((void)0)
#define JU_UNLOCK() ((void)0)
#else
#include "FreeRTOS.h"
#include "task.h"
/* joint_link is also fed by esp_link.c's task (display path): serialise. */
#define JU_LOCK()   taskENTER_CRITICAL()
#define JU_UNLOCK() taskEXIT_CRITICAL()
#endif

typedef enum { P_SYNC0, P_SYNC1, P_TYPE, P_LEN, P_PAYLOAD, P_CRC } pstate_t;

static pstate_t s_state = P_SYNC0;
static uint8_t  s_type, s_len;
static uint8_t  s_buf[ESPLINK_MAX_PAYLOAD];
static uint16_t s_idx;
static joint_uart_stats_t s_stats;

void JointUartRx_Reset(void)
{
    s_state = P_SYNC0;
    s_idx = 0u;
}

const joint_uart_stats_t *JointUartRx_Stats(void) { return &s_stats; }

static uint8_t frame_crc(void)
{
    /* CRC over TYPE, LEN, PAYLOAD, as esp_link.c and the senders compute it. */
    uint8_t tmp[ESPLINK_MAX_PAYLOAD + 2];
    tmp[0] = s_type;
    tmp[1] = s_len;
    for (uint16_t i = 0; i < s_len; i++) tmp[2 + i] = s_buf[i];
    return esplink_crc8(tmp, (size_t)(2u + s_len));
}

static void feed(uint8_t b, uint32_t t_end_us, uint32_t frame_us)
{
    switch (s_state) {
    case P_SYNC0:
        if (b == ESPLINK_SYNC0) s_state = P_SYNC1;
        break;
    case P_SYNC1:
        if (b == ESPLINK_SYNC1)      s_state = P_TYPE;
        else if (b != ESPLINK_SYNC0) s_state = P_SYNC0;
        break;
    case P_TYPE:
        s_type = b;
        s_state = P_LEN;
        break;
    case P_LEN:
        s_len = b;
        if (s_len > ESPLINK_MAX_PAYLOAD) {
            s_stats.len_err++;
            JointUartRx_Reset();
            return;
        }
        s_idx = 0u;
        s_state = (s_len == 0u) ? P_CRC : P_PAYLOAD;
        break;
    case P_PAYLOAD:
        s_buf[s_idx++] = b;
        if (s_idx >= s_len) s_state = P_CRC;
        break;
    case P_CRC:
        if (frame_crc() != b) {
            s_stats.crc_err++;
        } else if (s_type == ESPLINK_TYPE_JOINTS) {
            s_stats.frames++;
            JU_LOCK();
            (void)JointLink_OnFrame(s_buf, s_len, t_end_us, frame_us);
            JU_UNLOCK();
        } else {
            s_stats.other++;
        }
        JointUartRx_Reset();
        break;
    }
}

void JointUartRx_Drain(const uint8_t *ring, uint16_t size, uint16_t *tail, uint16_t head,
                       uint32_t t_head_us, uint32_t byte_ns, uint32_t frame_us)
{
    while (*tail != head) {
        uint32_t after = (uint32_t)((head + size - *tail - 1u) % size);
        feed(ring[*tail], t_head_us - (after * byte_ns) / 1000u, frame_us);
        *tail = (uint16_t)((*tail + 1u) % size);
    }
}
