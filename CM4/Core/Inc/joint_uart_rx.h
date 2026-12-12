/**
 ******************************************************************************
 * @file    joint_uart_rx.h
 * @brief   Byte-stream parser for the cart receiver's UART (M4, no HAL).
 *
 * The cart receiver XIAO sends esp_link frames (sync AA 55, type, length,
 * payload, CRC-8 Maxim) one way. This parser takes bytes from the DMA ring,
 * works out when each one ended on the wire, and hands every valid
 * ESPLINK_TYPE_JOINTS frame to JointLink_OnFrame. Other frame types are
 * counted and ignored; nothing is ever sent back.
 *
 * Unit-tested on the PC (tools/joint_link_sim/m4_joint_uart_test.c).
 ******************************************************************************
 */
#ifndef JOINT_UART_RX_H
#define JOINT_UART_RX_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t frames;     /* 0x30 frames passed to joint_link */
    uint32_t crc_err;    /* frames with a bad CRC */
    uint32_t len_err;    /* length byte over ESPLINK_MAX_PAYLOAD */
    uint32_t other;      /* valid frames of another type, ignored */
} joint_uart_stats_t;

/* Parser state only (after a UART restart). The counters stay. */
void JointUartRx_Reset(void);

/* Parse ring[*tail .. head), wrapping at size, and advance *tail.
 * t_head_us: SharedClock_Us() at the end of the byte just before head;
 * earlier bytes ended byte_ns apart. frame_us: JOINT_FRAME_US(the baud). */
void JointUartRx_Drain(const uint8_t *ring, uint16_t size, uint16_t *tail, uint16_t head,
                       uint32_t t_head_us, uint32_t byte_ns, uint32_t frame_us);

const joint_uart_stats_t *JointUartRx_Stats(void);

#ifdef __cplusplus
}
#endif

#endif /* JOINT_UART_RX_H */
